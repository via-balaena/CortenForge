# CortenForge Lab

An interactive Bevy + egui tutorial and sandbox covering all five CortenForge domains in one unified application.

## Run

```bash
cargo run -p cortenforge-lab --release
```

## Chapters (15 Playable Levels)

1. **Rigid Mechanics** (`mujoco` + `sim-bridge` + `sim-bevy`)
   - `1.1 Pendulum & Energy` — RK4 mechanical energy conservation and viscous damping.
   - `1.2 Double Pendulum Chaos` — sensitive dependence on initial conditions (Euler vs RK4).
   - `1.3 Joint Limits & Elastic Stops` — constraint-enforced limits and `solref` compliance.
2. **Contact & SDF** (`mujoco` + `cf-design`)
   - `2.1 Friction Slope Lab` — Coulomb static vs kinetic friction threshold on an inclined plane.
   - `2.2 Bounce & Contact Impedance` — tuning `solref` damping ratio to hit a bounce apex window.
   - `2.3 Concave SDF Ball-in-Bowl` — `cf-design` CSG subtraction compiled straight into SDF-native physics.
3. **Tendons & Muscles** (`mujoco` + `sim-bevy`)
   - `3.1 Spatial Tendon & Cylinder Wrap` — geodesic tendon wrapping around a cylinder obstacle.
   - `3.2 PD Servo Target Tracking` — live `kp` / `kd` gain tuning on a 2-DOF robot arm.
   - `3.3 Antagonist Hill Muscle Arm` — opposing biceps/triceps flexion and cocontraction.
4. **Soft & Coupled** (`sim-soft` + `sim-coupling` + `sim-bevy-soft`)
   - `4.1 Soft Sphere Drop & Settle` — Neo-Hookean tetrahedral FEM drop replayed at 10x slow motion.
   - `4.2 Compressive Block & Bounds` — soft-cube compression vs uniaxial stress/strain bounds.
   - `4.3 Two-Way Coupled Impact` — dynamic MuJoCo striker rebounding off a deformable silicone buffer.
5. **Design -> Print** (`cf-design` + `mesh-shell` + `mesh-lattice` + `mesh-printability`)
   - `5.1 Procedural Bio-Solid Sculptor` — live `Solid::smooth_union` + bore CSG sculpting and volume measurement.
   - `5.2 Articulated Tendon Finger` — print-in-place mechanism with tendon channels compiled to MuJoCo.
   - `5.3 Full Design -> Print Pipeline` — 5-stage gripper walkthrough: Design -> Sim -> Stress -> Gyroid Lattice -> FDM Printability.

## Controls

- **Left-drag**: orbit camera · **Right-drag**: pan · **Scroll**: zoom
- **`Space`**: play / pause · **`N`**: single step · **`R`**: reset level · **`C`**: reset camera · **`[` / `]`**: previous / next level
