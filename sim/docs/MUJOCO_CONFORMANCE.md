# MuJoCo Conformance Verification

> **Goal:** Systematically verify that CortenForge's sim-* crates correctly implement MuJoCo semantics.

---

## Overview

CortenForge's simulation stack is "MuJoCo-inspired" but not a direct port. This document outlines verification approaches to ensure behavioral compatibility where it matters (sim-to-real transfer, model loading) while acknowledging intentional divergences.

---

## Verification Approaches

### 1. MuJoCo Conformance Tests

Run MuJoCo's own test suite against CortenForge implementations.

**Strategy:**
- Extract test cases from MuJoCo's C test suite
- Translate to Rust test harness
- Compare numerical outputs within tolerance

**Key test categories:**
| Category | MuJoCo Source | CortenForge Target |
|----------|---------------|-------------------|
| Forward dynamics | `test/engine_forward_test.cc` | sim-core |
| Contact physics | `test/engine_collision_test.cc` | sim-core |
| Constraint solver | `test/engine_core_smooth_test.cc` | sim-core (PGS + CG + Newton contact solvers) |
| MJCF parsing | `test/xml_test.cc` | sim-mjcf |
| Sensor readings | `test/sensor_test.cc` | sim-core (pipeline sensors) |

**Implementation:**
```rust
// tests/mujoco_conformance/forward_dynamics.rs

#[test]
fn test_free_fall_matches_mujoco() {
    // MuJoCo reference: sphere drops 1m in ~0.45s under Earth gravity
    let model = sim_mjcf::load_model(SPHERE_DROP_MJCF).unwrap();
    let mut data = model.make_data();

    let dt = 0.002; // MuJoCo default timestep
    let mut t = 0.0;

    while t < 0.5 {
        data.step(&model).unwrap();
        t += dt;
    }

    let pos = &data.xpos[1]; // Body 1 (body 0 is world)
    // MuJoCo reference value (from mj_forward with same setup)
    let mujoco_z = 0.0123; // captured from MuJoCo run

    assert!((pos.z - mujoco_z).abs() < 1e-6, "Position diverged from MuJoCo reference");
}
```

**Status:** ✅ Complete — Phase 12 conformance suite.
Conformance tests run via `cargo test -p sim-conformance-tests` in `quality-gate.yml`.
Covers integration tests (forward dynamics,
collision, constraints, sensors, tendons, derivatives, sleeping, flex), and golden
flag tests (26 flag permutations validated against MuJoCo 3.5.0 reference data).

---

### 2. Systematic MJCF Documentation Comparison

Compare CortenForge's MJCF parser against MuJoCo's XML reference, element by element.

**MuJoCo XML Reference:** https://mujoco.readthedocs.io/en/stable/XMLreference.html

**Comparison matrix:**

#### Top-level elements
| Element | MuJoCo | sim-mjcf | Notes |
|---------|--------|----------|-------|
| `<mujoco>` | ✓ | ✓ | Root element |
| `<compiler>` | ✓ | ✓ | Full: angle, eulerseq, meshdir/texturedir/assetdir, autolimits, inertiafromgeom, boundmass/boundinertia, balanceinertia, settotalmass, strippath, discardvisual, fusestatic, coordinate |
| `<include>` | ✓ | ⚠️ | Expanded before the parse as MuJoCo's `IncludeXML` expands it: the name in any case, no children, each file by its path's text from the model's directory else the including file's, read to its size, refused in MuJoCo's words at the include (line 0 for a nested one); an included file's assets found in its directory where MuJoCo finds them; the model's own elements at their lines; an element an included file holds is located at its include's line, where MuJoCo names line 0; includes nested deeper than 1000 refused — a chain MuJoCo loads to 2500 deep among them (measured from Python's main thread, macOS arm64) —, where MuJoCo crashes on a cycle its set misses (D-INCLUDE-CYCLE) |
| `<option>` | ✓ | ✓ | Full: timestep, gravity, integrator, solver, cone, jacobian, wind, flags, etc. |
| `<size>` | ✓ | ⚠️ | Read as MuJoCo's reader reads it: `nkey` and the `nuser_*` sizes kept; the arena's sizes (D-ARENA) and `nuserdata` (D-USERDATA) with no effect |
| `<visual>` | ✓ | ⚠️ | Read as MuJoCo's reader reads it, with no effect: sim-mjcf draws nothing (D-VISUAL) |
| `<statistic>` | ✓ | ⚠️ | `meaninertia` computed, a written one refused (D-STATISTIC-MEANINERTIA); the other values accepted with no effect |
| `<default>` | ✓ | ✓ | Full Option<T> defaults system: `DefaultResolver` with four-stage pipeline (types → parser → merge → apply) for geoms, joints, sites, tendons, sensors, meshes, pairs, equalities, cameras, lights and materials; 91+ defaultable fields with `is_none()` guards; `childclass` propagation (body/frame), nested hierarchy resolution, undefined class validation; actuators since Rigid-loading PR RL-5b as MuJoCo keeps them, one actuator default per class that each actuator element writes in place (`actuator_spec.rs`) |
| `<custom>` | ✓ | ⚠️ | Numerics, texts and tuples read and checked as MuJoCo's reader checks them, each tuple's elements looked up as its compiler looks them up; none reaches the model, but a tuple keeps bodies from `fusestatic` and geoms from `discardvisual` (D-CUSTOM-NUMERIC-TEXT, D-CUSTOM-NUMERIC-OVERRUN, D-DISCARDVISUAL-REFERENCE, D-JOINT-MADE-UP-NAME) |
| `<extension>` | ✓ | ❌ | Plugin system, low priority |
| `<asset>` | ✓ | ⚠️ | Meshes and height fields made; materials, textures and skins (and `<deformable>` skins) read and checked as MuJoCo's reader and compiler check them, a texture's and a skin's files opened and read as their format (a texture's PNG only to its header), every name that refers to a material or a texture looked up where MuJoCo looks it up, with no effect but a material's alpha, which a rangefinder's ray reads (D-MATERIAL, D-TEXTURE, D-SKIN, D-DISCARDVISUAL-REFERENCE) |
| `<worldbody>` | ✓ | ✓ | Body hierarchy, `<frame>` element (pose composition, childclass, recursive nesting); cameras and lights read and checked as MuJoCo's reader and compiler read and check them, with no effect (D-CAMERA, D-LIGHT) |
| `<contact>` | ✓ | ✓ | `<pair>`, `<exclude>`, contype/conaffinity bitmasks |
| `<equality>` | ✓ | ✓ | Equality constraints |
| `<tendon>` | ✓ | ✓ | Fixed and spatial tendons; `springlength` attribute (single or pair values); deadband spring physics; default class support with solref/solimp/margin/material defaults |
| `<actuator>` | ✓ | ✓ | All 8 shortcut types (motor, position, velocity, damper, cylinder, adhesion, muscle, general) with MuJoCo-compatible gain/bias force model, GainType/BiasType dispatch, FilterExact dynamics. `<general>` supports explicit `gaintype`/`biastype`/`dyntype`/`gainprm`/`biasprm`/`dynprm` attributes with default class inheritance. Activation params (group/actlimited/actrange/actearly) parsed and defaultable; `lengthrange` parsed (a default's ignored, where MuJoCo's schema refuses it: book L47) and computed for muscles as MuJoCo's compiler computes it. Body transmission (adhesion) via `mj_transmission_body()` with contact normal Jacobian moment arms (§36). |
| `<sensor>` | ✓ | ✓ | Various sensor types |
| `<keyframe>` | ✓ | ✓ | State snapshots: `<key>` elements with qpos/qvel/act/ctrl/mpos/mquat/time, `Data::reset_to_keyframe()` |
| `<flex>` | ✓ | ✓ | MuJoCo's form: `body` names the vertex bodies, `element` the elements; a vertex body must be jointless with no joint above it, or have three slides along x, y and z, unrotated, with no joint or mocap body above it, one per vertex at its origin (else refused, a stated limitation); `node` refused; parsed via `parse_flex()` + `process_flex_bodies()` |
| `<flexcomp>` | ✓ | ✓ | In a body, a frame or the world body, made as MuJoCo's `mjCFlexcomp::Make` makes it, of every type but `mesh` and `gmsh` (refused); the forms sim-core does not run refused, as `builder/flexcomp.rs`'s module doc lists them; one in `<deformable>` refused, as MuJoCo's schema refuses it; parsed via `parse_flexcomp()` |

#### Body/Geom/Joint attributes
| Attribute | MuJoCo | sim-mjcf | Notes |
|-----------|--------|----------|-------|
| `body/@pos` | ✓ | ✓ | Position |
| `body/@quat` | ✓ | ✓ | Orientation |
| `body/@mocap` | ✓ | ✓ | Mocap body: kinematic input channel, world-child with no joints, FK override from `Data::mocap_pos`/`mocap_quat` |
| `body/@childclass` | ✓ | ✓ | Recursive default propagation to descendant elements (geoms, joints, sites); precedence: explicit class > nearest childclass > top-level default; undefined class validated pre-expansion |
| `body/@gravcomp` | ✓ | ✓ | Gravity compensation factor (0=none, 1=full); passive force via `mj_gravcomp()` at `xipos`, projected by `mj_apply_ft()` chain-walk (§35) |
| `body/@sleep` | ✓ | ✓ | Sleep policy: `auto` (default), `allowed`, `never`, `init` |
| `body/@euler` | ✓ | ✓ | Euler angles |
| `body/@axisangle` | ✓ | ✓ | Parsed in `parser.rs` |
| `body/@xyaxes` | ✓ | ❌ | Not parsed |
| `body/@zaxis` | ✓ | ❌ | Not parsed |
| `geom/@type` | ✓ | ✓ | sphere, box, capsule, cylinder, ellipsoid, plane, mesh |
| `geom/@size` | ✓ | ✓ | Shape-dependent sizing |
| `geom/@fromto` | ✓ | ✓ | Capsule/cylinder shorthand |
| `geom/@contype` | ✓ | ✓ | Contact type bitmask |
| `geom/@conaffinity` | ✓ | ✓ | Contact affinity bitmask |
| `geom/@condim` | ✓ | ✓ | Contact dimensionality (1, 3, 4, 6) — full variable-dim support |
| `geom/@friction` | ✓ | ✓ | Sliding, torsional, rolling |
| `geom/@solref` | ✓ | ✓ | Solver reference params |
| `geom/@solimp` | ✓ | ✓ | Solver impedance params |
| `geom/@material` | ✓ | ✓ | Parsed + defaultable; looked up before the bodies are compiled, its mesh's taken where the geom names none, as MuJoCo's `IndexAssets` does; its alpha read by a rangefinder's ray (`Model::geom_matid`) |
| `geom/@pos/quat` | ✓ | ✓ | Option<T> with defaults support for pos, quat, euler, axisangle, xyaxes, zaxis |
| `site/@material` | ✓ | ✓ | Parsed + defaultable; its class's looked up before the bodies are compiled (a composite's site's own), its own once every element is compiled, as MuJoCo's `IndexAssets` does |
| `tendon/@solref` | ✓ | ✓ | Solver reference params (parsed + defaultable, wired to model) |
| `tendon/@solimp` | ✓ | ✓ | Solver impedance params (parsed + defaultable, wired to model) |
| `tendon/@material` | ✓ | ✓ | Parsed + defaultable; its class's looked up before the bodies are compiled, its own once every element is compiled, as MuJoCo's `IndexAssets` does |
| `actuator/@actlimited` | ✓ | ✓ | Parsed, defaultable, wired to runtime via `mj_next_activation()` (§34) |
| `actuator/@actrange` | ✓ | ✓ | Parsed, defaultable, wired to runtime via `mj_next_activation()` (§34) |
| `actuator/@actearly` | ✓ | ✓ | Parsed, defaultable, wired to force computation in `mj_fwd_actuation()` (§34) |
| `joint/@type` | ✓ | ✓ | hinge, slide, ball, free |
| `joint/@axis` | ✓ | ✓ | Joint axis |
| `joint/@range` | ✓ | ✓ | Position limits |
| `joint/@limited` | ✓ | ✓ | Enable limits |
| `joint/@damping` | ✓ | ✓ | Joint damping |
| `joint/@stiffness` | ✓ | ✓ | Joint spring |
| `joint/@armature` | ✓ | ✓ | Rotor inertia (parsed, wired through defaults) |

**Action items:**
- [x] Implement `<compiler>` element (Phase 3 item #18 — `angle`, `meshdir`, `texturedir`) — Done: all A1–A12 attributes
- [ ] Implement `body/@xyaxes` and `body/@zaxis` orientation parsing
- [ ] Resolve remaining ⚠️ items: `<size>`, `<visual>`, `<asset>` (materials, textures and skins checked, not made)
- [x] Document intentional ❌ omissions (`<extension>`) in `sim/docs/ARCHITECTURE.md`
- [x] Add parsing tests for each ✓ attribute — Phase 7 comprehensive parsing tests

**Status:** ✅ Substantially complete — comparison matrix actively maintained through
Phases 5–13. Remaining gaps tracked as DT items in POST_V1_ROADMAP.md.

---

### 3. Real-World Model Loading

Load and validate models from established sources.

**Status (measured 2026-12-01 at Rigid-loading RL-12a2b's head, each file through
`load_model_from_file` in its own process):** 231 of the two submodules' 253 `.xml`
files (two of dm_control's are schema descriptions, not MJCF) load: 180 of
mujoco_menagerie's 188 and 51 of dm_control's 65. MuJoCo 3.5.0 loads 238 of the 253
(183 and 55), and we load 231 of those; we refuse 7 it loads: 4 for `<flag
nativeccd="disable">` (`D-NATIVECCD`); 2 for a plugin actuator (`D-UNREAD-ELEMENT`);
1 for a model asset, read only for `<attach>` (`D-UNREAD-ELEMENT`, `D-ATTACH`); each
refused rather than dropped. 15 files are refused by both. Before RL-12a2b (main
`1ed133b1`, measured the same way) 176 loaded. No test requires the submodules to
load (one sim-mjcf test, behind the `hfields` feature, opens a Menagerie scene if it
is there and accepts a failure), and CI does not check them out. The tables below
give each model's result.

**Implementation:** git submodules `sim/L0/tests/assets/mujoco_menagerie/` and
`sim/L0/tests/assets/dm_control/`.

#### MuJoCo Menagerie (Model Zoo)
https://github.com/google-deepmind/mujoco_menagerie

| Model | Category | Loads | Notes |
|-------|----------|--------|-------|
| `franka_emika_panda` | Robot arm | yes | 7-DOF manipulator |
| `universal_robots_ur5e` | Robot arm | yes | Industrial arm |
| `kuka_iiwa_14` | Robot arm | yes | 7-DOF arm |
| `unitree_go1` | Quadruped | yes | Walking robot |
| `unitree_go2` | Quadruped | yes | Walking robot |
| `unitree_h1` | Humanoid | yes | Full humanoid |
| `unitree_g1` | Humanoid | yes | Compact humanoid |
| `shadow_hand` | Dexterous hand | 4 of its 5 files (the others: 1 refused by MuJoCo too) | High-DOF hand |
| `robotiq_2f85` | Gripper | yes | 2-finger gripper |
| `anymal_c` | Quadruped | yes | `anybotics_anymal_c` |
| `anymal_b` | Quadruped | yes | `anybotics_anymal_b` |
| `agility_digit` | Humanoid | — | Not in the submodule; its `agility_cassie` loads (2 of 2 files) |
| `robotis_op3` | Humanoid | yes | Small humanoid |
| `google_robot` | Mobile manip | yes | Google robot |
| `google_barkour` | Quadruped | yes | Barkour robot |
| `aloha` | Dual arm | 2 of its 6 files (the others: 4 refused by MuJoCo too) | Bimanual robot |

#### DeepMind Control Suite
https://github.com/google-deepmind/dm_control

| Domain | Task | Loads | Notes |
|--------|------|--------|-------|
| `acrobot` | swingup | yes | Double pendulum |
| `ball_in_cup` | catch | yes | Ball manipulation |
| `cartpole` | balance | yes | Classic control |
| `cheetah` | run | yes | Planar runner |
| `finger` | spin | yes | Object manipulation |
| `fish` | swim | yes | 3D swimming |
| `hopper` | hop | yes | Single-leg hopper |
| `humanoid` | walk | yes | Full humanoid |
| `humanoid_CMU` | walk | yes | CMU humanoid |
| `manipulator` | bring_ball | yes | Arm with objects |
| `pendulum` | swingup | yes | Single pendulum |
| `point_mass` | easy | yes | 2D navigation |
| `reacher` | easy | yes | Planar arm |
| `swimmer` | swimmer6 | yes (a template: dm_control adds the links in Python) | Multi-link swimmer |
| `walker` | walk | yes | Bipedal walker |
| `quadruped` | walk | yes (since Rigid-loading RL-11b: its height field's counts with no elevation, as MuJoCo loads them) | 4-legged walker |
| `dog` | run | yes | Realistic dog |
| `stacker` | stack | yes | Block stacking |
| `lqr` | control | yes (a template: dm_control adds the bodies in Python) | LQR benchmark |

---

### 4. Numerical Trajectory Comparison

Run identical simulations in MuJoCo and CortenForge, compare trajectories.

**Methodology:**

1. **Reference generation:**
   - Run MuJoCo simulation (Python bindings)
   - Record state trajectory at each timestep
   - Export to JSON/binary format

2. **CortenForge simulation:**
   - Load same model
   - Run with identical parameters
   - Record state trajectory

3. **Comparison:**
   - Compute per-timestep error
   - Track error accumulation
   - Identify divergence points

**Reference capture script (Python):**
```python
import mujoco
import json

def capture_trajectory(model_path, duration=5.0, dt=0.002):
    model = mujoco.MjModel.from_xml_path(model_path)
    data = mujoco.MjData(model)

    trajectory = []
    t = 0.0

    while t < duration:
        mujoco.mj_step(model, data)

        trajectory.append({
            "time": t,
            "qpos": data.qpos.tolist(),
            "qvel": data.qvel.tolist(),
            "qacc": data.qacc.tolist(),
        })

        t += dt

    return trajectory

# Generate reference for pendulum
traj = capture_trajectory("pendulum.xml")
with open("pendulum_reference.json", "w") as f:
    json.dump(traj, f)
```

**Comparison test (Rust):**
```rust
#[test]
fn test_pendulum_trajectory_matches_mujoco() {
    let reference: Vec<TrajectoryPoint> =
        serde_json::from_str(include_str!("pendulum_reference.json"))
            .expect("Failed to load reference");

    let model = sim_mjcf::load_model_from_file("pendulum.xml").unwrap();
    let mut data = model.make_data();

    let mut max_position_error = 0.0;
    let mut max_velocity_error = 0.0;

    for ref_point in &reference {
        // Step simulation
        data.step(&model).unwrap();

        // Compare positions (qpos is the joint-space state)
        for (ours, theirs) in data.qpos.iter().zip(ref_point.qpos.iter()) {
            let error = (ours - theirs).abs();
            max_position_error = max_position_error.max(error);
        }

        // Compare velocities
        for (ours, theirs) in data.qvel.iter().zip(ref_point.qvel.iter()) {
            let error = (ours - theirs).abs();
            max_velocity_error = max_velocity_error.max(error);
        }
    }

    // Allow small numerical differences (different floating point paths)
    assert!(max_position_error < 1e-4, "Position error too large: {}", max_position_error);
    assert!(max_velocity_error < 1e-3, "Velocity error too large: {}", max_velocity_error);
}
```

**Error tolerance guidelines:**
| Metric | Acceptable | Concerning | Failing |
|--------|------------|------------|---------|
| Position error (per step) | < 1e-6 | 1e-6 - 1e-4 | > 1e-4 |
| Position drift (1s) | < 1e-4 | 1e-4 - 1e-2 | > 1e-2 |
| Velocity error (per step) | < 1e-5 | 1e-5 - 1e-3 | > 1e-3 |
| Contact force error | < 5% | 5% - 20% | > 20% |

**Status:** ✅ Complete — Phase 12 conformance suite includes trajectory comparison
infrastructure. Golden flag tests compare per-timestep `qacc` against MuJoCo 3.5.0
reference data with tolerance-based assertions.

---

## Intentional Divergences

Some differences from MuJoCo are by design:

| ID | Area | MuJoCo | CortenForge | Rationale |
|----|------|--------|-------------|-----------|
| A-MEMORY | Memory model | `mj_makeData` allocates one buffer and an arena; a step takes its scratch from the arena | `make_data` allocates the arrays sized by the model; a step still allocates (its vectors are not pooled) | Not yet pooled |
| A-THREADS | Threading | A thread pool (`mjThreadPool`) | Rayon | Rust ecosystem |
| A-GPU | GPU | Custom CUDA / MJX (JAX) | Removed (rebuild when needed) | — |
| A-SOLVER | Contact solver | Custom sparse | PGS + CG/PGD + Newton (reduced primal, §15) with variable condim (1/3/4/6), elliptic friction cones | Maintainability |
| A-VIS | Visualization | Built-in | Separate L1 crate | Headless training |

These are architectural. A deliberate difference a model shows — a document we
refuse on purpose that MuJoCo 3.5.0 loads, or a value we compute differently on
purpose — is a row of the divergence registry,
`sim/L0/tests/assets/census/divergences.tsv` (ID, area, MuJoCo, ours, kind,
test). The parity census (`sim/L0/tests/mujoco_conformance/layer_e_census.rs`)
checks every `divergence=<ID>` note in its `verdicts.tsv` against that file; a
document we refuse because of a defect not yet fixed carries a `known=` note
instead.

---

## Test Infrastructure

### Directory structure
```
sim/L0/tests/
├── Cargo.toml
├── mujoco_conformance/
│   └── mod.rs              (migration stub — tests moving to integration/)
├── integration/
│   ├── mod.rs
│   ├── model_data_pipeline.rs   (Model/Data pipeline tests)
│   ├── batch_sim.rs
│   ├── cg_solver.rs
│   ├── collision_edge_cases.rs
│   ├── collision_performance.rs
│   ├── collision_plane.rs
│   ├── collision_primitives.rs
│   ├── collision_test_utils.rs
│   ├── default_classes.rs
│   ├── derivatives.rs
│   ├── equality_constraints.rs
│   ├── implicit_integration.rs
│   ├── keyframes.rs
│   ├── mjcf_sensors.rs
│   ├── newton_solver.rs
│   ├── passive_forces.rs
│   ├── rk4_integration.rs
│   ├── sensors.rs
│   ├── site_transmission.rs
│   ├── sleeping.rs
│   ├── spatial_tendons.rs
│   ├── tendon_springlength.rs
│   ├── exactmeshinertia.rs
│   ├── flex_unified.rs
│   └── validation.rs
└── assets/
    ├── mujoco_menagerie/  (git submodule)
    └── dm_control/        (git submodule)
```

> **Note:** The `mujoco_conformance/` directory is a stub — conformance tests live in
> `integration/` using the Model/Data API.

### CI integration

Conformance tests run in the existing `quality-gate.yml` workflow via
`cargo test -p sim-conformance-tests`. No separate workflow is needed —
the conformance test crate is a first-class member of the CI pipeline.

MuJoCo reference data is pre-generated and committed as `.npy` files in
`sim/L0/tests/assets/`. Reference generation uses `gen_conformance_reference.py`
with MuJoCo 3.5.0.

---

## Progress Tracking

| Approach | Priority | Status | Notes |
|----------|----------|--------|-------|
| Conformance tests | High | ✅ Complete | Phase 12 — 26 golden flag permutations |
| Doc comparison | Medium | ✅ Substantially complete | Maintained through Phases 5–13 |
| Model loading | High | Partial | 53 of the submodules' 253 files load (2026-10-20, §3) |
| Trajectory comparison | High | ✅ Complete | Golden flag tests with MuJoCo 3.5.0 reference data |

### §5 — Site-Transmission Actuator Conformance

**Status:** ✅ Complete (7 conformance tests, MuJoCo 3.5.0 reference values)

Acceptance criterion 22 of the site-transmission spec (`future_work_2.md` §5) verified:
actuator length, velocity, force, and generalized forces match MuJoCo ≤ 1e-8 tolerance.

| Test | Mode | Gear | Joints | Status |
|------|------|------|--------|--------|
| 22a | Mode A (no refsite) | translational `0 0 1 0 0 0` | 2× hinge(Y) | ✅ |
| 22b | Mode A (no refsite) | rotational `0 0 0 0 1 0` | 2× hinge(Y) | ✅ |
| 22c | Mode B (with refsite) | translational `0 0 1 0 0 0` | 2× hinge(Y) | ✅ |
| 22d | Mode B (with refsite) | rotational `0 0 0 0 1 0` | hinge(Y) + hinge(X) | ✅ |
| 22e | Mode B (with refsite) | mixed `1 0 1 0 1 0` | hinge(Y) + hinge(X) | ✅ |
| 22f | Mode A (no refsite) | translational `0 0 1 0 0 0` | free joint (6-DOF) | ✅ |
| 22g | Mode B (position kp=100) | translational `0 0 1 0 0 0` | 2× hinge(Y) | ✅ |

**Files:** `integration/site_transmission.rs` (tests 22a–22g)

---

### §12 — Analytical Derivatives Conformance

**Status:** ✅ Complete (Parts 1 & 2, 30+ tests) — FD + analytical qDeriv + hybrid transition Jacobians

The derivative infrastructure (`sim-core/src/derivatives.rs`) is verified by
30 integration tests in `integration/derivatives.rs` covering acceptance criteria 1–23 from
the spec, plus additional tests for Part 2 functions (hybrid transition Jacobians,
quaternion integration Jacobians, dispatch API).

| MuJoCo Function | CortenForge | Verification | Status |
|-----------------|-------------|--------------|--------|
| `mjd_transitionFD` (pure FD) | `mjd_transition_fd()` | FD convergence, centered vs forward, quaternion handling, contact sensitivity, integrator coverage | ✅ |
| `mjd_smooth_vel` | `mjd_smooth_vel()` | Combined qDeriv matches FD of smooth forces to `1e-4` | ✅ |
| `mjd_passive_vel` | `mjd_passive_vel()` | Diagonal damping exact, tendon damping matches FD to `1e-6`; flex edge damping through the hybrid (`hybrid_velocity_columns_take_flex_edge_damping`) | ✅ |
| `mjd_actuator_vel` | `mjd_actuator_vel()` | Affine gain/bias velocity derivative matches FD to `1e-6` | ✅ |
| `mjd_rne_vel` | `mjd_rne_vel()` | Coriolis matrix (hinge, ball, free joints) matches FD to `1e-5` | ✅ |
| `mjData.qDeriv` | `Data.qDeriv` | Dense nv×nv (MuJoCo uses sparse) — values match | ✅ |
| `mjd_quatIntegrate` | `mjd_quat_integrate()` | SO(3) Jacobians via Rodrigues formula (right Jacobian + adjoint) | ✅ |
| `mjd_transitionFD` (hybrid) | `mjd_transition_hybrid()` | Analytical columns where it can, FD for the rest; matches pure FD | ✅ |
| `mjd_transition` (dispatch) | `mjd_transition()` | Public API dispatch (FD-only or hybrid based on config) | ✅ |

**Validation utilities:** `validate_analytical_vs_fd()` compares hybrid vs pure FD
Jacobians. `fd_convergence_check()` verifies FD convergence at two epsilon scales.
`max_relative_error()` computes element-wise max relative error.

**Design divergence:** MuJoCo stores `qDeriv` in sparse band-limited format.
CortenForge uses dense `DMatrix<f64>` (target models have nv < 100).

---

### §13 — Full Implicit Integrator

**Status:** ✅ Complete — ImplicitFast + Implicit integrators with analytical derivatives

Two additional integrator variants that use the full velocity-derivative Jacobian `qDeriv`
instead of `ImplicitSpringDamper`'s direct mass-matrix modification approach:

| Integrator | D Assembly | MuJoCo Equivalent |
|------------|-----------|-------------------|
| `ImplicitFast` | passive + actuator vel | `mjINT_IMPLICITFAST` |
| `Implicit` | passive + actuator vel + Coriolis | `mjINT_IMPLICIT` |

**Verification:** tests in `integration/implicit_integration.rs` covering:
- Tendon-coupled damping stability (AC-1)
- Actuator velocity stability (AC-2)
- Zero-damping equivalence with Euler (AC-4)
- Coriolis delta between Implicit and ImplicitFast (AC-5)
- Tendon spring explicit treatment (AC-8)
- Analytical vs FD derivative consistency — ImplicitFast (AC-9)
- Analytical vs FD derivative consistency — Implicit (AC-10)
- Positive velocity feedback steps as MuJoCo's, under both implicit integrators (AC-16)
- Diagonal regression — existing ImplicitSpringDamper tests pass (AC-3)

**Breaking change:** MJCF string `"implicit"` now maps to the full `Implicit` variant.
Use `"implicitspringdamper"` for the direct mass-matrix modification mode
(joint diagonal + tendon non-diagonal K/D via DT-35).

**Design note (KA#8):** ImplicitFast analytical derivatives use the full `qDeriv`
(including Coriolis from `mjd_smooth_vel`) in the RHS but the fast-approximated LHS
(without Coriolis). This matches MuJoCo's intentional design.

---

### §16 — Sleeping / Body Deactivation

**Status:** ✅ Complete (Phases A, B, C)

Full tree-based sleeping/deactivation system matching MuJoCo's model, implemented
in three phases with comprehensive test coverage.

| Phase | Scope | Tests | Status |
|-------|-------|-------|--------|
| A | Per-tree sleeping (countdown, wake detection, pipeline skip, RK4 guard, since removed) | 27 | ✅ |
| B | Island discovery (DFS flood-fill, since replaced by islands from the constraint rows), cross-tree coupling, qpos change detection | 33 | ✅ |
| C | Selective CRBA, partial LDL factorization, awake-index iteration | 33 | ✅ |

**Key verification properties:**

| Property | Test approach | Status |
|----------|---------------|--------|
| All-awake bit-identity | Sleep-enabled model with all bodies awake matches pre-sleep code bit-identically | ✅ |
| Selective CRBA correctness | Awake DOFs' `qM` entries match full CRBA; sleeping DOFs' `qM` preserved | ✅ |
| Partial LDL correctness | Awake DOFs' `qLD` matches full factorization; sleeping `qLD` preserved; SPD preserved | ✅ |
| Islands on and off | Forces with islands match those with `DISABLE_ISLAND` within the test's tolerance | ✅ |
| Energy continuity | Total energy continuous across sleep/wake transitions | ✅ |
| Indirection equivalence | Awake-index loops match branch-per-body/DOF loops bit-identically | ✅ |
| Per-function bit-identity | Each pipeline function individually bit-identical when all bodies awake | ✅ |

**Test categories:**
- Sleep state machine: countdown timer, policy resolution, init-sleep refusal
- Parity with MuJoCo 3.5.0: `sleep_parity.rs` against goldens from the oracle
- Wake conditions: user forces (bytewise check), contacts, tendons, equality, qpos change
- Pipeline skip: FK, collision, velocity, passive forces, integration, sensors
- Island discovery: singleton, chain, contact coupling, disable flag
- Sleep-cycle linked list: two-tree, single-tree, wake propagation
- Selective CRBA: awake-identical, sleeping-preserved, wake-recomputes, multi-tree, deep chain
- Partial LDL: awake-identical, sleeping-preserved, solve-correct, SPD-preserved, multi-tree independence
- API: `Data::sleep_state()`, `Data::tree_awake()`, `Data::nisland()`

**Files:** `sim/L0/tests/integration/sleeping.rs`, `sim/L0/core/src/island/` (sleep/wake/island implementation)

---

### §6B — Flex Solver Unification

**Status:** ✅ Complete (21 acceptance tests)

Unifies the deformable simulation pipeline with the rigid constraint solver,
matching MuJoCo's flex architecture. The previous `sim-deformable` crate (XPBD
solver) has been deleted.

| Component | Implementation | Tests | Status |
|-----------|----------------|-------|--------|
| Model data extension | `flex_*` fields, `nq_rigid`/`nv_rigid` | AC9 (rigid regression), AC10 (MJCF round-trip) | ✅ |
| Mass + LDL | `mj_crba_flex()`, `mj_factor_flex()` | AC8 (pinned vertices) | ✅ |
| Collision | `collide_body_flex()` (a body's geoms against a flex's elements, as MuJoCo's driver) | AC2 (flex-rigid contact) | ✅ |
| Edge constraints | flex equality rows (`EqualityType::Flex`) in unified Jacobian + penalty path | AC5 (edge stiffness) | ✅ |
| Bending | Passive spring-damper in `mj_fwd_passive()` | AC6 (bending stiffness), AC20 (stability clamp) | ✅ |
| Integration | `mj_integrate_pos_flex()`, gravity, damping | AC1 (cloth drape), AC3 (solid compression) | ✅ |
| MJCF parsing | `<flex>`, `<flexcomp>` | AC10–AC15 (parsing, flexcomp types) | ✅ |

**Key verification properties:**

| Property | Test approach | Status |
|----------|---------------|--------|
| Rigid regression | All rigid-only tests pass unchanged when `nflex == 0` | ✅ |
| Pinned vertex immobility | `qpos` at pinned DOFs unchanged after stepping | ✅ |
| Edge stiffness | Extension matches `ΔL = F·L/(E·A)` within 1% | ✅ |
| Bending resistance | Deflection matches Euler-Bernoulli within 5% | ✅ |
| Bending stability clamp | No NaN/divergence with large `k_bend` | ✅ |
| MJCF round-trip | Parse → build → verify counts and topology | ✅ |

**Files:** `sim/L0/tests/integration/flex_unified.rs` (21 tests), `sim/L0/core/src/` (flex pipeline — `forward/`, `constraint/`, `dynamics/`), `sim/L0/mjcf/src/builder/` (flex building)

---

### §36 — Body-Transmission Actuators (Adhesion)

**Status:** ✅ Complete: as MuJoCo's `mjTRN_BODY`, an active contact counts through its rows (the
normal row, or each pyramid row at 0.5/(dim − 1)) and a contact in the gap through its normal
Jacobian (ledger-L124, closed by book P43).

Body transmission (`ActuatorTransmission::Body`) for adhesion actuators, matching
MuJoCo's `mjTRN_BODY` in `engine_core_smooth.c`.

| MuJoCo Function | CortenForge | Verification | Status |
|-----------------|-------------|--------------|--------|
| `mj_transmission()` (mjTRN_BODY case) | `mj_transmission_body()` | Contact normal Jacobian moment arms, negated average, no gear | ✅ |
| `mj_jacDifPair()` helper | `compute_contact_normal_jacobian()` | J(b2) − J(b1) sign convention via the contact Jacobian's normal row (`compute_contact_normal_row`, through `mj_jac`) | ✅ |
| Body name → ID resolution | `builder/` body branch | Replaces former `ModelConversionError` with name lookup | ✅ |
| Phase 3 force application | `mj_fwd_actuation()` Body arm | Moment-based `qfrc += m * force` (merged with Site arm) | ✅ |
| Actuator velocity | `mj_actuator_velocity()` | The sparse dot of the stored moment row (a body's: its nonzero entries) with `qvel`, in `mju_dotSparse`'s grouping | ✅ |
| Derivatives | `derivatives/hybrid.rs` | Over the stored moment row (a body's: its nonzero entries): `qDeriv[(k, p)] += moment[p] * (moment[k] * dforce_dv)` | ✅ |

**Key MuJoCo conformance properties:**

| Property | Verification | Status |
|----------|--------------|--------|
| Sign convention | `J(b2) − J(b1)` matches `mju_sub(jacdifp, jac2p, jac1p)` | ✅ |
| No gear multiplication | Moment arms computed without gear (force magnitude from `gainprm[0]` only) | ✅ |
| Negated average | `moment *= -1.0 / count` matches MuJoCo's adhesion sign chain | ✅ |
| Flex contact skip | `contact.flex_vertex.is_some()` contacts excluded | ✅ |
| Pipeline ordering | `mj_transmission_body_dispatch()` runs after `mj_collision()`, before `mj_sensor_pos()` | ✅ |
| Zero contacts | No contacts → moment stays zero, length = 0 | ✅ |

**Files:** `sim/L0/core/src/forward/actuation.rs` (body transmission + dispatch), `sim/L0/core/src/derivatives.rs` (Body arm), `sim/L0/mjcf/src/builder/` (body name resolution + sleep policy), `sim/L0/tests/integration/adhesion.rs` (13 tests, AC1–AC14)

---

### §32 — Pyramidal Friction Cone Conformance

**Status:** ✅ Complete (AC12/AC13 cross-validated against MuJoCo 3.5.0)

Pyramidal friction cone implementation verified against MuJoCo 3.5.0 with 5%
tolerance. Pyramidal cones linearize friction constraints into `2×(condim−1)`
facet rows per contact, each treated as an independent unilateral constraint.

| Test | Scenario | Assertions | Status |
|------|----------|------------|--------|
| AC12 | Sphere on flat ground, condim=3 | qpos\_z within 5%, f\_normal ≈ 10.247, f\_friction ≈ 0 | ✅ |
| AC13 | Sphere on 30° inclined plane, condim=3 | f\_normal ≈ 8.487 within 5%, \|f\_friction\| ≈ 0.697 within 5%, friction concentrated in one tangent direction | ✅ |

**Files:** `integration/unified_solvers.rs` (AC12–AC13 tests, plus 13 additional pyramidal tests for row counts, R scaling, force recovery, Newton classification, etc.)

---

## References

- [MuJoCo Documentation](https://mujoco.readthedocs.io/)
- [MuJoCo XML Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)
- [MuJoCo GitHub (tests)](https://github.com/google-deepmind/mujoco/tree/main/test)
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- [DeepMind Control Suite](https://github.com/google-deepmind/dm_control)
