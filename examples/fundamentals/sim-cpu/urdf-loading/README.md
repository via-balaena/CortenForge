# URDF Loading — URDF-to-Model Pipeline

Nine examples covering the full URDF loading pipeline: parsing URDF XML,
converting to MJCF, and compiling to a `mujoco::MjModel`. Each example
isolates a single URDF feature.

The pipeline is: URDF XML → `mujoco::parse_urdf_str()` → `MjSpec` → `mujoco::compile()` → `MjModel`/`MjData`
(`sim_bridge::load_urdf` from URDF text, or `mujoco::load_model_urdf_file` from disk, which resolves
mesh files relative to the URDF directory).

## Examples

Eight visual examples (Bevy window with HUD and orbit camera) plus one
headless validator:

| Example | Type | What it demonstrates |
|---------|------|---------------------|
| [revolute](revolute/) | Visual | Revolute pendulum, period + energy tracking |
| [prismatic](prismatic/) | Visual | Slide joint with spring, period tracking |
| [continuous](continuous/) | Visual | Unlimited revolute wheel, torque → velocity ramp |
| [fixed](fixed/) | Visual | Fixed joint fuses into parent, body count reduces |
| [mimic](mimic/) | Visual | `<mimic>` → equality constraint, 2:1 leader-follower |
| [geometry](geometry/) | Visual | Box + cylinder + sphere size conversion |
| [inertia](inertia/) | Visual | Diagonal vs fullinertia, different precession |
| [damping-friction](damping-friction/) | Visual | Three pendulums: no-loss, damped, friction |
| [stress-test](stress-test/) | Headless | Full pipeline regression gate (35 checks, incl. error-variant handling) |

## Key conversions

| URDF | MJCF | Notes |
|------|------|-------|
| `revolute` | `hinge` + range from `<limit>` | Limited when both bounds are written and lower < upper, as MuJoCo's importer reads it |
| `continuous` | `hinge` + `limited="false"` | No limits |
| `prismatic` | `slide` + range from `<limit>` | Limited as `revolute` |
| `fixed` | eliminated by `fusestatic="true"` | Body merges into parent |
| `floating` | `free` + range from `<limit>` | 6 DOF (3 translate + 3 rotate); the range is stored, never limits |
| `spherical` | `ball` + range from `<limit>` | 3 DOF; not in URDF's specification, read as MuJoCo's importer reads it |
| `planar` | slides `_TX`, `_TY` + hinge `_RZ` | 3 DOF in plane, built as MuJoCo's importer builds it; `<limit>` limits `_TX` |
| `box size="x y z"` | `box size="x/2 y/2 z/2"` | Full → half extents |
| `cylinder r l` | `cylinder size="r l/2"` | Full → half length |
| `sphere r` | `sphere size="r"` | Unchanged |
| `<dynamics damping>` | `damping="..."` | Velocity-dependent |
| `<dynamics friction>` | `frictionloss="..."` | Velocity-independent |
| `<mimic>` | `<equality><joint polycoef>` | Polynomial coupling |

## Running

Visual examples open a Bevy window:

```
cargo run -p example-urdf-revolute --release
```

Headless examples print to console and exit:

```
cargo run -p example-urdf-stress-test --release
```

Orbit: left-drag | Pan: right-drag | Zoom: scroll
