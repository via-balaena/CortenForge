# The rocket catch: a booster caught tail-first in a soft pocket

2026-12-13. A plan, written before the code. It is the "then" of `SOFT_CUDA_EXECUTOR_PLAN.md` §1: the CUDA executor
is done (M1–M6, #1138), and the rocket's coupling design was left open in its §6.

## 1. What it is

- **The demo.** A returning booster cuts its engines a few metres up and falls tail-first into a soft pocket in the
  ground. The pocket grips it and brings it to rest: no legs, no net, no propulsive touchdown.
- **The insertion fixture, grown up.** The tube on its mandrel is a soft bore gripping a rigid cylinder with a round
  nose, by interference and friction. Here the cylinder is free. Its motion comes from gravity and the pocket's force
  on it, not from a pose track. That two-way coupling is the new physics; the contact law, the friction and the
  executors are the ones the tube checked.
- **At full scale.** The 20 mm tube stays the test bed whose oracles check the solver.
- **The end**, as M6's was: the catch drawn live, in real time, on the CUDA executor.

## 2. Decisions

From Jon:

1. **Full size, medium-lift** (2026-12-12). This revises the model-rocket scale chosen earlier the same day.
2. **A generic Falcon 9-class booster** (2026-12-13), not any vehicle as built. It is 3.7 m across, 41 m tall and
   25 t when it lands, with its centre of mass low (§3). Its tail is a plain solid base with a rounded edge: no engine
   bells, no legs, no grid fins. Its distance field is analytic, as the mandrel's is.
3. **It arrives at about 10 m/s** (2026-12-13): the engines cut about 5 m above the mouth with the booster nearly
   hovering. A free fall over 5.1 m gives 10.0 m/s.
4. **A funnel, and friction** (2026-12-13). The bore narrows below the booster's radius, so the liner grips the body
   and Coulomb friction brakes it. The taper centres a booster that arrives off the axis, and a floor catches what
   speed is left. Friction turns the energy into heat where a cushion would store it, so the booster does not bounce
   out.

Proposed here, and confirmed by Jon (decision 16):

5. **Vented.** The air is not modelled, and the pocket is built so that it need not be (§4c).
6. **The coupling runs on the host, at f64, after each step** (§6b). It moves into the step's CUDA graph only if a
   measurement asks for it.
7. **The CPU and CUDA executors carry the catch.** The wgpu executor (`sim-gpu`, the Mac's) does not follow for now:
   the new trait methods refuse on it, by name.
8. **Tet4 throughout.** Tet10 comes after the catch, as decided: the element and the physics do not change in the
   same step.

From Jon, later on 2026-12-13, after §9's estimates were reworked:

9. **A grip band.** The bore grips the booster over a band of length `ℓ`, and below it steps back out to clearance.
   A bore that grips all the way down brakes harder the deeper the booster goes, so its peak is about twice its mean.
   A band brakes at a nearly constant force, so a faster arrival goes deeper, not harder (§9).
10. **Damping.** The settle runs at its own mass damping, chosen to settle fastest (§5). The catch runs with none: all
    its loss is physical, friction's and the liner's own. The liner's loss is a fixed material property, its
    viscosity set to 10 % of critical at the booster's rocking frequency in the band, which R3 measures (§9).
11. **T3 asks that the booster stay caught** (§8), not that it never move up: a small spring-back at the stop is
    physics.
12. **The sizing has two stages** (§8): a grid over the band's five variables, as a baseline, then an evolutionary
    search over a free bore profile. The evolved design must beat the baseline before its held-out run counts.
13. **The Goodhart rules live in the sizing tool**, not in `goodhart-gate`. Jon owns the held-out file; it runs once,
    on the frozen design; the result is logged to a file that is only appended to, and committed.

From Jon, after R3's findings (2026-12-13):

14. **The coupling predicts the booster moving with the nodes it holds** (§6a). Predicted from the step before's force
    alone, a booster gripped in the band chattered (§7, R3).
15. **The sizing runs on the 50k-class pocket** (§8). The 10k-class one grips about 2.5 times harder than the finer
    two, which agree within 3 %. The held-out meshes are the 100k-class pocket and a finer one.

From Jon, on Claude's proposals, and after they asked that the pocket last many landings with little upkeep
(2026-12-14):

16. **Decisions 5–7 stand**: vented, the coupling on the host, the CPU and CUDA executors.
17. **T2 is the net deceleration** (§8): the pocket's force along the booster's axis, less its weight, over its mass,
    at most 4 g averaged over 10 ms, so the pocket pushes with at most five times the weight. The sideways force and
    the bending moment are reported, not gated: there is no vehicle figure for them.
18. **T5 gains two checks** (§8): the energy the contact loses is never negative, and the prediction never misses by
    a millimetre.
19. **The held-out pass rule** (§8): T1, T3, T4, T5 and T6 on every case; T2 on every case but the three-at-once one;
    the finer meshes agreeing with the 50k-class one. A failure spends the held-out file.
20. **The finer held-out mesh has about 200k elements**: the 100k-class one's cell counts, each 1.25 times.
21. **Built for many landings** (§4d). A steel shell, bolted to its foundation, holds the liner bonded inside it,
    as the model's held nodes are. The band's liner is in pads that can be replaced. Nothing lubricates the catch:
    friction is its brake.
22. **The vent runs through a steel collar** the liner is bonded to (§4c): no hole in the rubber has a free edge to
    tear. It drains rain too.
23. **A wet catch** (§8): rain on the band cuts the friction. Training has it 30 % lower, the held-out set halved.
24. **T6, durable** (§8): no crack the liner carries grows, so landing after landing does not wear it out. It is
    scored, as T1–T4 are.
25. **The booster leaves by the shell opening, then a lift** (§4d), not by tipping the pocket. R4 does not simulate
    it.

## 3. The booster

- **Its frame.** The origin is the centre of mass, and `z` runs along the axis toward the nose. The base is at
  `z = −12 m`.
- **Its figures.** These are round numbers chosen for a generic booster, not any vehicle's data:

  | | |
  |---|---|
  | Radius | 1.85 m |
  | Length | 41 m |
  | Mass `m_b` | 25 000 kg |
  | Centre of mass above the base | 12 m |
  | Inertia about a transverse axis through the centre of mass | 3.0 × 10⁶ kg m² (radius of gyration 11 m) |
  | Inertia about its axis | 6 × 10⁴ kg m² |
  | Radius of the base's rounded edge | 0.25 m |

- **Its distance field.** A cylinder of radius 1.85 m with a flat base, its edge rounded at 0.25 m: exact, then baked
  over the part the pocket can reach, the lowest 8 m, with a margin. The cell starts at the tube's rule, a twentieth of
  the radius (9 cm).
  - Above the grid, the clamped lookup reads the grid's top face. For a straight cylinder that is the exact distance,
    so the body runs on upward without a taller grid.
  - With the origin at the centre of mass, the moment every executor already sums each step, about the body origin as
    posed at the step's start (`Monitors::contact_moment`), is the moment about the centre of mass.

## 4. The pocket

### 4a. Its shape

Starting values. §8's sizing sets the five marked †.

- **A rigid pit**: a steel shell of radius 3.2 m and depth 7 m, bolted to its foundation (decision 21). The liner is
  bonded to its wall and floor and to the vent's collar, so the nodes there are held.
- **The liner's bore**, from the top (decision 9):
  - the mouth: radius 2.5 m, 0.65 m of clearance around the booster;
  - the funnel: narrowing to the band over 2.5 m, a half-angle of 17° †;
  - the grip band: radius 1.75 m †, 0.10 m (5.4 %) inside the booster, 2 m long †;
  - the relief: below the band the bore steps back out over 0.3 m to radius 2.0 m, 0.15 m of clearance, down to the
    floor pad;
  - the floor pad: 0.8 m thick, with a vent of radius 0.8 m at its centre, through a steel collar (§4c).
- **The material**: Yeoh at `C₂ = 0` (neo-Hookean), μ = 0.3 MPa †, ν = 0.49 (the tube's case 0), ρ = 1100 kg/m³, and
  a Kelvin–Voigt viscous time `η/μ` of 10.6 ms: 10 % of critical at the booster's rocking frequency in the band,
  3.03 Hz, as R3 measured both (decision 10). Friction `μ_f` = 0.5 †.
- **Why those values are plausible.** The tube's case 0, at 10 % interference with free walls, reads a contact
  pressure of 0.124 μ. The band needs a mean of about 85 kPa (§9), 0.28 μ at 0.3 MPa. A nearly incompressible liner
  bonded to a rigid wall is far stiffer than a free tube, so the starting point is in range. The sizing finds where.

### 4b. The mesh

- **A revolved structured mesh**, generalizing `fixtures::tube::Tube`. A quadrilateral mesh of the cross-section in
  `(r, z)` has two blocks, the wall and the floor pad, with the same nodes on the line they share. It is turned
  through `n_θ` cells, and each cell is split into six tetrahedra around one diagonal, as `Tube`'s are, so shared faces
  match. Nodes lie exactly on circles, as the tube's do.
- **Built from a bore profile.** The bore is a polyline `r(z)` from the mouth to the floor pad, and the mesh is
  generated from it: at each level the cross-section's nodes run from the bore out to the pit wall. §8's second stage
  changes the shape with no new meshing code.
- **A level on every corner of the bore**, so every size meshes the same bore. With levels evenly spaced, each size
  cut the band's corners at its own heights: its nodes at the band's radius ran over 1.86, 1.80 and 1.94 m at
  50k, 100k and 200k, of the plan's 2 m (R4). Between corners the levels are even, each stretch given at least one
  cell and the rest going where the cells are longest.
- **The vent keeps the centre open**, so no element meets the axis.
- **Four sizes**, fixed before any catch is run: 10k, 50k and 100k, in the spirit of the tube's, and a 200k held
  out (decision 20).
- **Checks**, which are also §8's validity rules for any profile: every element positively oriented; the smallest
  dihedral angle and the largest aspect ratio reported for each size; the held nodes exactly those on the pit and on
  the vent's collar.
- A pocket that is not a solid of revolution could be meshed by `sim-soft`'s isosurface stuffing (`sdf_bridge`). This
  one does not need it.

### 4c. Air

- At 10 m/s the booster sweeps 10.75 m² of air: 108 m³/s.
- Through a single vent of radius 0.4 m, that air leaves at about 214 m/s, with about 27 kPa under the base: 295 kN,
  more than the booster's weight (245 kN).
- To keep the air's pressure under 2 kPa (21.5 kN on the base), the pocket needs about 1.9 m² of vent. The pad's
  central vent, at a radius of 0.8 m, is 2.0 m², with the pit floor vented below it: 1.7 kPa, 18 kN.
- So "vented" is a requirement on the design, not a free assumption. With it met, the air is not modelled. Modelling
  it is later work, and it might be worth doing: a controlled air cushion is a brake too.
- **The vent is lined by a steel collar** the liner is bonded to (decision 22). A hole cut in the rubber would leave a
  free edge for a tear to start from, at the pad's most strained ring; bonded to steel, the rubber has none. The
  collar is the pocket's drain too. The vent's radius stays out of the sizing, so every design keeps the 2 kPa.

### 4d. Many landings

- **A steel shell** of the pit's size, bolted to a foundation, with the liner bonded inside it (decision 21). The
  foundation carries the liner's weight, about 1.7 MN, and the catch's peak, about 1.2 MN at T2's limit.
- **The band's liner in pads**, bonded to shell segments, so the part the booster slides on is the part replaced.
- **No lubricant in the catch.** Friction is the brake (decision 4): halving `μ_f` takes about twice the normal
  force for the same stop, so more interference, more strain and less life. Rain does it anyway, so the design must
  meet its targets wet (decision 23).
- **The release** (decision 25). The band that stops the booster at T2's 4 g grips it with about five times its
  weight at rest, and gravity pulls with at most once its weight, even upside down: tipping the pocket cannot let
  it slide out. It would also swing about 200 t of pocket, and put about 2.6 MN m through the booster's tail, which
  is not built to be held as a cantilever. Instead the shell's band segments open outward by about the band's
  interference, 0.1 m, the grip falls to near nothing, and the booster is lifted out, as boosters are handled. A
  pneumatic backing behind the band, let down to release, is the lighter choice, but it makes the band far softer,
  which changes the catch (§10).
- **The friction's heat** goes almost all into the booster's metal skin: aluminium's thermal effusivity is about
  40 times silicone's, so the liner takes about 2 % of the catch's 2.4 MJ and warms a few kelvin at its face. Wear
  and fatigue limit the liner, not heat (§9, T6).

## 5. Gravity in the soft body

- **Nothing in the solver has gravity today**: there is no body force in `sim-soft-explicit`. The tube did not need
  one. At full scale it is not optional: at the bottom of a 7 m pit the liner's own weight is about 75 kPa, a quarter
  of μ.
- **What changes.** A uniform body force per unit mass `g`, a model constant uploaded once
  (`ExplicitModel::with_gravity`).
  - The integrate phase adds `m g` to each node's force; phase 8 keeps the node to its free directions, as it does
    every force.
  - The contact phase's prediction adds it too. Without it, the predicted landing is off by `g Δt²`.
  - A new monitor holds gravity's work on the soft body, so the energy balance still closes:
    `W_contact + W_gravity = U + K + D`.
- **`g = 0` changes nothing.** The tube's runs stay word for word (`cpubase`). Each node's weight is `−0` along an axis
  without gravity: adding `−0` keeps every bit, where adding `+0` turns a `−0` into `+0`.
- **A catch starts from the settled pocket.** A settle run, with the booster held out of reach, ends when the kinetic
  energy is below 10⁻⁶ of the internal energy. Its state is kept (`Executor::snapshot`), and every catch starts from
  it (`Executor::set_state`).
  - The settle runs at its own mass damping, about twice the liner's slowest angular frequency, which damps that mode
    critically and settles fastest (decision 10). Damping more slows it again (R1, §7).
  - The resting shape does not depend on the damping. R3 settles at two values and compares the sag.

## 6. The coupling

### 6a. The scheme

The booster is a rigid body. Its pose (the centre of mass's position and the orientation) is known at whole steps,
and its velocity and angular momentum at half steps, as the nodes' are. Each step `n`, from `t` to `t + Δt`:

1. **The free pose**: the booster's pose at the step's end with no contact on it, `P*`, from its velocity and
   gravity.
2. **The soft body's internal forces**, phases 1–5, as in any step.
3. **The held mass** (decision 14): each surface node runs the contact phase's own law, with the same inputs, as if
   the booster were at `P*`. A node the law moves by `g` adds its mass to the booster's, `w Jᵀ A J` with
   `w = m (1 + αΔt/2)`, and needs `w Jᵀ g` of it: `g` is the law's whole step, friction included. `A` is every free
   direction for a node the law holds sticking, and the normal alone, over the law's reach, for any other. The sums
   are a 6 × 6 matrix and a 6-vector about the centre of mass, taken in the fixed f64 tree (`Executor::held_mass`).
   Nothing in it is read from the step before, so a run started from a set state is the same on any executor.
4. **Predict** the pose the step ends at, `P̃ = P* + δ` with `(𝕄 + M_c) δ = −gap`, `𝕄` the booster's own mass and
   inertia: the booster and the nodes it holds moving as one over the step, by their momenta and the nodes' forces
   this step (`RigidBody::held_prediction`). With nothing held, `P̃ = P*`.
5. **The contact phase and the rest of the step**, with the booster at `Pₙ` and `P̃`. The contact phase puts each
   penetrating node back on the booster's surface at `P̃`, as it puts them on the mandrel.
6. **Read the step's contact totals**: the resultant `Fₙ` on the nodes and its moment `Mₙ` about the centre of mass,
   in the same tree. The booster gets their negatives.
7. **Advance the booster**: `v_{n+½} = v_{n−½} + Δt (g − Fₙ / m_b)` and `x_{n+1} = x_n + Δt v_{n+½}`. The angular
   momentum takes `−Mₙ Δt`, and the orientation turns by the angular velocity over the step, renormalized.

- **Momentum is exact, up to rounding.** Each step the nodes gain `Fₙ Δt` and the booster loses it, whatever was
  predicted. This holds where the contacting nodes are free: the force a constraint carries goes to the ground, not
  the booster. In the pocket, every node the booster can touch is free.
  - The angular momentum about any fixed point is exact too, because the moment is taken with each node where it was
    at the step's start. The central difference keeps `Σ m xₙ × vₙ₊½` up to `Δt Σ xₙ × fₙ`, and the booster loses
    exactly that.
- **Where it is approximate.** The pocket met the booster at `P̃`, and the booster ends where `Fₙ` takes it. Where the
  held mass is the whole story, linear and with every node held as counted, the two are the same: the scheme is the
  merge of the booster and its nodes, exact in one step. What it leaves out is what it misses by:
  - how a slipping node's friction changes with the booster's move: it grows with the normal force and turns with
    the slip, where the held mass counts it as fixed;
  - a node that starts or stops touching within the step, and the turn's second order.
  - In the band they come to 0.05–1 µm a step, rms, and under 8 µm at worst (R3).
- **Why the held mass** (R3). §6a first predicted from the step before's force alone: within a step, the kinematic law
  then treats the booster as infinitely heavy. A body under about four times the mass or the turning inertia of the
  nodes it holds chatters that way: the nodes, put where the body was to be, push it somewhere else, and the error
  grows each step. In the band the booster outweighs the nodes it holds only 3–9 times.
- **The prediction is about where the surface is, not about energy.** Without any prediction, R2's bounce's energy,
  its contact time and its rebound are the same to five figures. The nodes meet the booster again at each step's
  start, so the gap does not build up, unless it feeds back, as above.

### 6b. Where it runs

- **On the host, at f64, after each step** (decision 6).
  - The host code is the same for every executor. Given the same contact totals, the booster's poses come out
    identical, so the CPU and CUDA executors stay bit for bit.
  - The cost is two reads a step, each waiting for the device: the held mass after phase 5, and the totals after the
    step. With the held mass's own lookup, a coupled step takes 210 µs on the 50k-class pocket, against 105 µs for
    the same step uncoupled (R3). The held mass could be read with the step before's totals, at one read a step, if
    the sizing's cost asks for it.
- **Real time leaves room for those reads.** At full scale the stable step is far longer than the tube's: 0.74 ms on
  the 50k-class pocket with the liner's viscosity, against the tube's 85.6 µs, and a coupled step takes 210 µs of it.
- **Moving the integration into the step's graph**, as a one-thread kernel, waits until a measurement asks for it.

### 6c. What the code gains

- **`Executor::step_contact()`**: the last step's resultant, moment and normal force, the tree totals each executor
  already forms. It is a read, not new physics. It is `None` on the wgpu executor.
- **`Executor::set_step_poses(now, next)`**: the step's two poses, given directly in place of the track. The track
  stays for prescribed runs, and `set_poses` returns to it.
  - A two-sample track through `set_poses` would do the same job, except that it interpolates at
    `((t + Δt) − t) / Δt`, which rounds.
- **`ExplicitModel::with_gravity`** (§5).
- **A module, `rigid`**: the booster's state and its integrator, at f64. `Stepper::couple` takes a body and runs
  §6a's four steps.
- **Monitors.**
  - Gravity's work on the soft body (§5).
  - No split of the damping loss: the catch has no mass damping (decision 10), so its damping loss is the
    viscosity's alone.
  - The booster's state every step: pose, velocity, acceleration and the pocket's force on it
    (`Stepper::body_samples`).

## 7. Milestones and their gates

| | Milestone | Gate |
|---|---|---|
| R1 | Gravity in the soft body (§5) | With `g = 0`, `cpubase` word for word. With `g` on, the CPU and CUDA executors bit for bit. A laterally confined column under its own weight settles to the oracle's top displacement, `ρ g H² / (2 (λ + 2μ))`, within 1 % on the finest mesh, at a strain of at most 1 %. The energy balance closes as before |
| R2 | The coupling (§6) | The integrator alone: free flight is the exact parabola at the steps, to rounding, and an axisymmetric body's torque-free precession matches the analytic solution. Momentum: a booster striking a free-floating block (no gravity, no damping, nothing held) leaves the total momentum within 10⁻⁵ of the booster's at f32. The bounce: a flat base dropped frictionless on a confined pad (narrower than the base, far lighter than the booster, elastic, no damping; uniaxial strain, at most 1 %) stays in contact for `π √(m_b / k)`, with `k = (λ + 2μ) A / h`, and rebounds at its impact speed, both within 2 %. In the bounce, the booster's books: its change in kinetic and potential energy plus the obstacle work, within 1 % of its kinetic energy at impact. The CPU and CUDA executors bit for bit on a coupled run. The read's cost measured |
| R3 | The geometry (§3, §4) | The booster's baked field against its exact formula at the grid points. The pocket's mesh, built from a bore profile, and its checks (§4b), at three sizes. The pocket settles under gravity at its own damping (§5) at each size with no inverted element; its sag reported, and the same within 1 % settled at two dampings. The stable step at each size measured. Gravity with the coupling: a light body at rest on a confined pad under gravity, the pad carrying its weight within 0.1 % and compressed within 1 % of `(m g / A + ρ g h / 2) h / (λ + 2μ)`, at a strain of at most 1 %. The booster at rest in the band: its rocking frequency and decay measured |
| R4 | The catch, sized (§8) | Before the first catch: the 200k pocket built and checked (§4b), the vent's collar held, and T5's miss bound confirmed on the nominal arrival. Stage A's grid, then stage B's evolution, scored on the training arrivals; the chosen design's held-out run, once, reported against T1–T6 and passed by decision 19's rule |
| R5 | Drawn live | The catch, from engine cut to rest, in a Bevy app beside `tube-live`, at simulated over wall time of at least 1 on the 4070 Ti at the chosen size. The booster's speed, its deceleration in g and its depth are on screen, and the liner is coloured by contact pressure |

### Status (2026-12-14)

- **R1 done: gravity in the soft body.**
  - **The model.** `ExplicitModel::with_gravity` takes the body force per unit mass, refusing one that is not
    finite. `node_gravity_forces` gives each node's weight, `m_a g`: for a uniform body force on the four-node
    tetrahedron, the lumped load is the consistent one. Every zero component is `−0`, because `x + (−0)` is `x` for
    every `x`, where `x + (+0)` turns a `−0` into `+0`.
  - **The kernels.**
    - `surface_contact`'s prediction and `node_advance` add each node's weight to its force, last.
    - `node_boundary` records the weight's work over the step (`Boundary::gravity_work`), as it records the
      contact's.
    - The monitors carry `gravity_work`, and `gates::energy_balance` counts it.
  - **The executors.**
    - The CPU and CUDA executors upload the weights once, and sum gravity's work per node in f64, as they sum the
      contact's. The boundary record is now 10 words. The PTX module is regenerated.
    - The wgpu executor refuses a model with gravity, by name (`SoftError::Gravity`; decision 7).
- **The gate held.**
  - **`g = 0`: `cpubase` word for word**, all four runs (683 034 words).
    - With `+0` weights in place of `−0`, these four runs are identical too, so `−0` is not what keeps them.
    - It keeps the claim for every run: a zero force or velocity keeps its sign.
  - **The CUDA suite** (48 tests) passes unchanged at `g = 0`.
  - **Under gravity, bit for bit.** At `g = (17, −23, −98.1)` m/s², about ten g and along no axis, CUDA matches the
    CPU at f32:
    - on every conformance fixture, every phase and every read;
    - through the stepping loop, the frictional tube over 1 200 steps and the viscous block over 600.
  - **The column** (`tests/gravity.rs`): 0.5 m of the silicone, held at its foot and moving only along its axis.
    - **The oracle.** The gate named the small-strain sag. The test uses the exact one-dimensional solution in the
      solver's own law, at finite strain, a closer reference. The two are 0.43 % apart at this column's 0.45 % strain.
    - **The sag** is within 0.0015 %, 0.0004 % and 0.0001 % of the exact solution at 8, 16 and 32 layers: second
      order, against a gate of 1 %.
    - **f32** settles within 2.9 × 10⁻⁸ of f64.
  - **The energy.**
    - The balance closes within 4.9 × 10⁻⁵, gravity's work included.
    - Gravity's work equals the drop in potential energy to 2 × 10⁻¹⁶.
    - It is 2.003 times the internal energy, as settling from rest under a load gives to first order: half is
      stored, half damped.
- **Beyond the gate: a block resting on a floor.**
  - A free block on a frictional floor: the floor holds its weight to 1.4 × 10⁻¹², and no node starts a step inside it
    (8.9 × 10⁻¹⁹ m).
  - Without its weight in the contact's prediction, nodes start steps 4.1 × 10⁻⁷ m inside, close to `g Δt²`
    (4.4 × 10⁻⁷ m), and the test fails.
  - The column cannot see that term: nothing touches it.
- **Each new check was seen to fail.**
  - The weight taken out of the prediction fails the resting block.
  - The CUDA executor given no weights fails both of its gravity tests.
- **Learned.** Damping a body to rest takes the rate of its slowest mode. Damped at its axial modes' frequency, the
  block's shear mode was overdamped, and after 0.05 s the floor held only 98.6 % of its weight.
- **The review.** A `/code-review` found nothing. A cold review that ran experiments on the 4070 Ti found no fault in
  R1's code: every figure above reproduced, and the CPU and CUDA executors stayed bit for bit under every gravity it
  tried. It found the energy balance unfit for what R2 to R4 ask of it, a fault older than R1.
  - **The balance had no start.** A catch starts from the settled pocket (§5), whose energy is all there at the first
    read; counted from none, the balance read 100 % off. `gates::energy_balance_from` counts from the monitors read
    before the first step.
  - **It read `U` half a step late.** The works, the damping's loss and the kinetic energy are at `t_{n+½}`, `U` at
    `t_{n+1}`. The error is of first order in the step: 3.3 % on the undamped column, 13 to 23 % on a block's impact
    on a floor.
  - **The fix.** The read also gives `half_step_internal_energy`, `U(u_n) − ½ Δt f_n · v_{n+½}` with
    `u_n = u_{n+1} − Δt v_{n+½}`. On a linear body this is `½ u_nᵀ K u_{n+1}`, the energy the central difference
    conserves, and the gate balances it.
    - The undamped column closes within 6.6 × 10⁻⁶, and the impacts within 4.2 and 6.7 × 10⁻⁴, without and with
      friction. Both fall with the square of the step.
    - `U + ½ Δt P`, with `P` the elastic forces' power, was tried first and was worse on impact (39 %). It
      overcounts the fastest modes, which an impact excites.
  - **Its limit.** Before the first step there is no step's force, so a start that moves while loaded is off by
    `½ Δt f · v` (1 % on the column given a 10 mm/s kick). A start at rest, as the catch's is, is exact, and so is a
    start read after the first step.
  - **CUDA stays bit for bit.** It rebuilds `u − Δt v` on the host with the CPU's arithmetic and runs the read's
    energy kernels over it. The random-order fuzz and the extremes test now compare the new monitor and gravity's
    work, which they did not before.
  - **Each new check was seen to fail.** The step left unreset by `set_state` fails the random-order fuzz on CUDA,
    and a new test on the CPU. The power term dropped fails 7 of the 9 phase-and-read tests on CUDA, and the three
    balance tests on the CPU.
  - **The balances the suite gates, before and after:** contact with friction and damping, 2.5 × 10⁻³ to 3.1 × 10⁻⁷;
    the tube's validity, 2.3 × 10⁻⁴ to 3.8 × 10⁻⁶; viscosity, 5.5 × 10⁻⁴ to 2.5 × 10⁻⁶; the settled column, 4.9 × 10⁻⁵
    to 1.8 × 10⁻⁶.
  - **Smaller.** `Monitors::finite` is now tested on gravity's work. The CUDA gravity test's assertion says that it
    reads the CPU's step. §4c, §5 and the liner's mass are corrected.
- **R2 done: the coupling.**
  - **The executors.**
    - `Executor::set_step_poses(now, next)` poses the obstacle for a step directly, in place of its track. The contact
      phase reads the two poses as it reads a track's. A state set without anchors is anchored to `now`, and
      `set_poses` returns to the track.
    - `Executor::step_contact()` reads the last step's totals. The CPU executor keeps them. CUDA's `contact_row`
      kernel also writes them to a buffer of their own, read once a step.
    - The wgpu executor refuses step poses by name (`ObstacleError::StepPoses`) and reads no totals, so
      `Stepper::couple` refuses it (decision 7).
    - The kernels did not change: the contact phase already took a start pose and an end pose.
  - **The body.** `rigid::RigidBody` is symmetric about its axis, with a transverse and an axial inertia, under its own
    gravity. A step is a kick, `v += Δt (g + F / m)` and `L += Δt M`, then a drift.
    - In the drift the centre of mass moves by `Δt v`. The rotation follows the body's torque-free motion, which for
      an axisymmetric body is exact in closed form: a turn about `L` by `Δt |L| / I_t`, then about the body's own
      axis by `Δt σ`, with `σ = (L · e₃)(1/I_a − 1/I_t)`. The two commute.
    - So a free body precesses exactly at any step, and a body under a moment is second order, as the nodes are.
  - **The loop.** `Stepper::couple(body, state)` runs §6a's four steps, at f64 on the host, and records the body every
    step: its state, the predicted pose, the pocket's force and moment on it, and its acceleration.
  - **The fixtures** (`fixtures::coupling`): a body with a flat base, whose distance field is a half-space and so
    exact in the tricubic lookup. It strikes a free block, or falls on a confined pad.
- **The gate held.**
  - **The integrator alone**:
    - Free flight is on its parabola to 2.0 × 10⁻¹² m over 235 m and 2 000 steps. Its kinetic and potential energy,
      both read at the half step, hold within 5 × 10⁻¹³.
    - A free booster's angular velocity in its own frame follows Euler's equations within 9 × 10⁻¹⁴ of itself, at
      steps of 1 ms, 50 ms and 0.7 s alike. Its axis precesses about `L` at `|L| / I_t` within 4.5 × 10⁻¹⁵.
    - A constant moment turns a body through `½ (M / I_t) t²` within 5 × 10⁻¹⁶ rad.
  - **Momentum.** A body twice the block's mass strikes a free block of 3 × 3 × 2 cubes off its centre, falling
    across it and turning, with friction 0.5. The block takes 43 % of the momentum.
    - The total momentum holds within 3.3 × 10⁻⁸ of the body's at f32, against a gate of 10⁻⁵, and within
      1.7 × 10⁻¹⁶ at f64.
    - The angular momentum about the origin holds within 3.8 × 10⁻⁸ at f32 and 4.0 × 10⁻¹⁶ at f64.
  - **The bounce.** The booster, 25 t, falls at 8 mm/s onto a confined pad of the liner, 0.1 m square and 0.4 m
    tall. It weighs 4.4 kg, a spring of 3.825 × 10⁵ N/m. The peak strain is 0.51 %.
    - **Contact time.** It lasts 0.80135 s, 0.23 % under `π √(m_b / k)`, against a gate of 2 %.
    - **A closer oracle.** The pad's own law at finite strain stiffens as it is pressed, and gives 0.80062 s. The run
      is within 0.09 % of that, and 0.14 % at half the step.
    - **Rebound.** The booster leaves at 0.99997 of the speed it came.
    - **The booster's books.** Its change in kinetic energy plus the obstacle work is off by 2.7 × 10⁻³ of its
      kinetic energy at impact, against a gate of 1 %.
      - The whole of that is the offset of reading `½ m v²` at the half step against the obstacle's move over the
        step: `Σ ½ m Δt² |a|²`, which is `(π² / 2) / N` for a bounce of `N` steps.
      - It falls at first order in the step. The two agree within 1 %, and their difference is at most
        3 × 10⁻⁶.
    - **The whole system's energy** holds within 1.6 × 10⁻⁵ of the impact energy: the booster's kinetic energy and
      the pad's `U + K + D`, all read at the half step.
    - **The prediction.** The pad met the booster within 5.7 × 10⁻¹¹ m of where it went, against 5.9 × 10⁻⁹ m
      without the prediction.
  - **The CPU and CUDA executors stay bit for bit, coupled.** Every body step, every read and the final state match on
    the strike, and on the bounce over its 1 850 steps of contact. K2's tube run is still bit for bit, and so are the
    CUDA suite's other tests.
  - **Uncoupled runs are unchanged**: `cpubase` word for word, all four runs.
  - **The read's cost** (`sim-cuda`'s `coupled_timing` example). A coupled step costs 13 to 39 µs more than a held
    one, over three runs on the tube's 10k, 50k and 100k meshes. Against a catch's step of about 4 ms that is 1 % at
    most, so the integration stays on the host (decision 6).
- **Each new check was seen to fail.**
  - CUDA's step totals left unwritten fails all three of its coupled tests.
  - Step poses ignored on the CPU fails four tests, the strike's momentum among them.
  - The moment's sign kept, not flipped, fails the momentum and the step's-totals tests.
  - The prediction made without the step before's force fails the bounce's gap.
  - The drift without the spin term fails Euler's equations.
  - CUDA's state anchored to the track, not to `now`, fails its step-poses test.
- **Learned: the prediction is about where the surface is.** §6a first said the pocket would otherwise take some 3 %
  of the catch's energy. Without it, the bounce's energy, contact time and rebound are the same to five figures. What
  the prediction buys is a pocket that meets the booster where it goes: here 1 % of the unpredicted gap.
- **R3 done: the geometry, and the coupling that holds.**
  - **Built.** `fixtures::catch`: the booster's exact distance field, baked at a twentieth of its radius and at half
    that in bricks near its surface; the pit; a bore `Profile` and the plan's `Band` (decision 9); the `Pocket`, its
    liner meshed from any profile as two blocks turned about the axis; the mesh's quality; the settle and its damping.
    `Stepper::into_executor`, so a run can go on under another damping. `sim-cuda`'s `catch_rocking` example.
  - **The booster's field.** Exact at its grid points. Between them, within 0.52 mm outside and 0.39 mm to half a
    cell inside, against a gate of 1 mm. The coarse grid alone read 1.3 and 1.6 mm off where the base meets its
    rounded edge, whose curvature jumps there; hence the finer bricks. Deeper inside, toward the edge's centre of
    curvature, 1.1 mm: contact never takes a node there.
  - **The mesh.** 9 984, 50 112 and 102 912 elements. Conforming: its boundary triangles are exactly the section's
    boundary turned. Dihedral angles 14–122°, aspect ratios at most 2.35, the shortest edges 0.157, 0.105 and
    0.079 m, on the vent's ring. The held nodes are exactly those on the pit.
  - **The settle.** Every size settles with no inverted element, in 200 to 500 steps. Settled at twice and at once the
    liner's estimated slowest frequency, the shapes agree within 0.13 %, 0.02 % and 0.29 %. The largest sag is 22.4,
    22.6 and 22.7 mm; the band's face sags 21.7, 21.5 and 21.6 mm, against 31.3 mm for an endless liner. The stable
    step is 1.93, 1.05 and 0.86 ms; CUDA takes 67, 103 and 140 µs a step. The 10k settle is bit for bit on CUDA.
  - **Gravity with the coupling.** A 4.4 kg body at rest on R2's pad under gravity is held up by its weight to 10⁻⁶,
    and sinks within 0.064 % of the oracle. A body of a tenth of the pad's top nodes' mass and a hundredth of their
    turning inertia does the same, within 0.028 %.
  - **The coupling chattered, and the held mass fixes it** (decision 14, §6a).
    - Found: a body under about four times the mass, or the turning inertia, of the nodes it holds chattered step to
      step. On R2's pad three times chattered and four settled; in the band, the nodes the booster holds weigh 7.0,
      3.8 and 3.0 t, so it outweighs them 2.8–3.7 times at 10k and 5–9 times finer. At 50k and 100k its force turned
      back on 45–49 % of steps, swinging by up to 16 times its weight.
    - A 1-D model of a body on spring-held nodes put the old scheme's limit at a fifth of the body's mass, as found.
      Merging with the nodes' last step's forces, a step late, was still unstable where the nodes are stiff. Merging
      with this step's forces is stable at every ratio tried.
    - The first held mass took its nodes from the last step's contacts, at a pose a step on under the last force.
      A light body flew off: the pose amplified the last moment, and a node's first contact went uncounted. Taken
      about the free pose, with the nodes found by a lookup there, every case tried rests.
    - R3's review found it predicting a law not quite the contact phase's: the normal where the node lands, not
      where it is; a stuck node's anchor off the surface, which the law does not use along the normal; no reach;
      and stuck or slipping read from the last step's contacts, which a state set after another run kept. It now
      runs the law itself at the free pose, and nothing in it comes from the step before. A run from a set state
      is the same to the bit on a fresh executor as on one that ran before; on the code before, it was not.
    - With it, the booster in the band: the prediction misses by 0.05–1 µm rms, under 8 µm at worst. The force's
      roughness step to step is 3–10 % of the booster's weight, from nodes sticking and slipping one by one. R2's
      runs are unchanged in their gates.
    - **Bit for bit on CUDA**, in R2's runs and in the 10k pocket: the booster let go above the funnel at 1 m/s,
      gripped there over 381 steps, 277 touching, with 4 087 node-steps stuck and 10 057 slipping.
    - The cost: the held-mass kernel, with its own lookups, and a second read a step. A coupled step takes 210 µs
      at 50k and 275 µs at 100k, about twice an uncoupled one.
  - **The rocking.** The booster, driven 2.4 m into the band, held, and let go. The drive shears the liner down, and
    the sheared liner throws it up 0.4–0.5 m, after which it bounces on the liner. At 50k and 100k:
    - **3.03 and 3.02 Hz**, against §9's estimate of 2.6;
    - with Ecoflex's viscous time, 0.3 ms, damped at 0.8 % of critical, and still moving at 5 s;
    - with 10.6 ms, 10 % of critical at 3.03 Hz by a spring and dashpot: **10.3 % measured** at both sizes, at rest
      (under 1 cm/s) 3.07 and 2.93 s after the release, held up by its weight within 0.05 % over the last 0.1 s.
      It costs the step 29 % at 50k (1.05 to 0.74 ms), where §9 had feared five times.
  - **The 10k pocket is too stiff for the band** (decision 15). Held in it, the booster meets a normal force of
    17.3 MN at 10k, 6.9 MN at 50k and 6.7 MN at 100k, and is thrown out at 29 m/s.
  - **The plan's band grips far too hard.** Held in it, the booster is pushed up by 15–17 times its weight; 3 g
    takes 4. R4's sizing is for that.
  - **How the chatter was found.** The gravity check first used a body with a turning inertia of 10⁻³ kg m², about
    the nodes' own. It never came to rest.
- **R4 in progress: before the first catch.** Decisions 16–25 fixed the targets, the pass rule and the pocket's
  build.
  - **The vent's collar** (decision 22): the nodes on the vent's bore are held. Every size settles as before: steps
    of 1.98, 1.05, 0.86 and 0.65 ms, sags of 22.4–22.6 mm, the band's face 21.3–21.6 mm. The 10k settle is still bit
    for bit on CUDA.
  - **The 200k pocket** (decision 20): 41 280 nodes and 215 520 elements; dihedral angles 14.5–123.8°, aspect ratios
    at most 2.30, the shortest edge 0.063 m. It settles in 600 steps at 301 µs a step. With the plan's liner its step
    is 0.36 ms, 35 % under the 100k's where the elastic step alone would lose 20 %: the viscous limit goes with the
    cell's square. A coupled step takes 434 µs, 1.2 times slower than real time; a held-out catch takes seconds.
  - **A level on every corner of the bore** (§4b). With levels evenly spaced, each size had its own band.
  - **The grip after the drive in does not converge with the mesh.** Driven 2.4 m into the band and held, the
    booster meets a normal force of 7.51, 7.18 and 8.04 MN at 50k, 100k and 200k. With friction off it is 6.55,
    5.96, 5.88 and 5.77 MN at 10k to 200k: the mesh converges, and what differs is the shear the sliding locks into
    the liner, 22–39 % of the grip. The rocking agrees all the same: 3.05, 3.04 and 2.97 Hz, 10.3, 10.3 and 10.0 %
    of critical, at rest in 3.1–3.2 s.
    - **So R4 starts with the nominal catch at 50k, 100k and 200k**, against decision 19's 5 % on the stopping
      depth and the peak deceleration. If the catch disagrees as the hold does, the choice is Jon's: a friction law
      with some rate dependence, which is the usual regularization of sliding with Coulomb friction, or training on
      a finer mesh.
  - **On the 10k pocket the nominal arrival is thrown back.** At 10 m/s the liner's face slips, then sticks to the
    booster and is sheared down, and the shear throws it back up at 2 m/s. The 10k pocket grips far too hard (R3),
    and this is the plan's unsized band; it is the CUDA test of that strike, bit for bit over 371 steps.
  - **The review** (`/code-review` of R1 to here, before the PR) found one fault. A coupled run's executor, taken by
    `Stepper::into_executor` into a loop without the coupling, kept the last step's two poses, and on every step the
    obstacle jumped back and moved through that step's motion again. No caller did that yet: each coupled again. It
    now comes back on a track of one pose, the body's last. `tests/coupling.rs` checks it: struck mid-impact, the old
    executor's first uncoupled step did 8 % of the work so far again.
  - **Still to do before stage A:** T5's miss bound on the nominal arrival; T2's, T5's and T6's readings in the sizing
    tool.

## 8. The sizing (R4)

- **The targets, fixed before the first catch is run.** Proposals, except where marked as Jon's; Jon fixes them.
  - **T1, it stops**: the booster comes to rest with its base above the floor pad, or reaches the pad at 1 m/s or
    less.
  - **T2, gently enough** (decision 17): its net deceleration along its axis, the pocket's axial force less its
    weight over its mass, averaged over 10 ms, peaks at 4 g or less: the pocket pushes with at most five times its
    weight. The 10 ms is about 13 steps on the 50k-class pocket: it smooths the force's step-to-step roughness and
    the stiff first contact Kelvin–Voigt viscosity reads (§9), and not a real load, which lasts far longer. The
    peak sideways force and bending moment are reported beside it.
  - **T3, it stays caught** (Jon, decision 11): after its lowest point the base never rises more than 0.5 m, and
    within 5 s of first stopping it is at rest (under 1 cm/s) inside the pocket.
  - **T4, held**: at rest, the pocket's vertical force on it equals its weight within 1 %.
  - **T5, valid**: no inverted element; the liner's largest principal stretch at most 2, the neo-Hookean's range;
    the booster's energy books and the pocket's, as R2 read them, each closing within 1 % of the energy the pocket
    takes. And (decision 18):
    - **No energy made.** The gap between the two books, the friction's heat and the contact's loss, is never
      negative beyond rounding: a design that draws energy out of the contact is using the numerics.
    - **The coupling in its tested range.** The prediction misses by under 1 mm, the booster field's own gate; it
      misses by about 1 µm in the band (§7, R3). The bound is confirmed on the nominal arrival before stage A.
  - **T6, durable** (decision 24): no crack the liner carries grows, so landing after landing does not wear it out
    by fatigue.
    - Below a tearing energy `T₀` a crack in rubber does not grow at all (Lake and Lindley, 1965: about 50 J/m² for
      vulcanized rubbers). PDMS cracks were still seen creeping at 35 J/m², so `T₀` = 30 J/m² here.
    - A flaw of depth `c` where the strain energy density is `W` meets a tearing energy `T = 2 k W c`, with
      `k ≈ π / √λ`. So the liner's isochoric strain energy density, `W̄ = μ/2 (Ī₁ − 3)`, stays under `T₀ / (2 k c)`.
    - With `c` = 0.5 mm, a flaw the band may carry between inspections, that is about 10 kJ/m³: a stretch of about
      1.16 in tension at μ = 0.3 MPa. At 0.1 mm it would be about 55 kJ/m³, a stretch of about 1.38.
    - **Taken over the bore's elements**, where the booster's sliding makes the flaws. The bonded edges (the pit's
      corners and the vent's collar) are reported apart: their corners are singular in any elastic solution, so a
      peak there only grows with the mesh.
    - These are estimates from other rubbers (§10); a real liner's compound would be measured.
- **Validity is pass or fail, never a score.** A design that breaks T5 or the mesh checks (§4b) is discarded, not
  traded against its other margins.
- **The score**: a design's worst margin across T1–T4 and T6, each as a fraction of its limit, over the training
  arrivals.
  Both stages maximize it.
- **The training arrivals**, all on the 50k-class mesh (decision 15): the nominal (10 m/s, on the axis, upright),
  four milder than the held-out ones: 9 and 11 m/s, 0.15 m off the axis, tilted 1°, and the nominal wet, its friction
  30 % lower (decision 23).
- **Stage A, the baseline** (decision 12): a grid over the band's five variables, four values each, 1 024 designs:
  - the funnel's half-angle, 5–25°;
  - the band's interference, 1–8 % of the radius;
  - the band's length `ℓ`, from 0.5 m to the floor pad;
  - the liner's μ, 0.1–1 MPa;
  - the friction `μ_f`, 0.3–0.8.
- **Stage B, evolved** (decision 12): an evolutionary search (CMA-ES, or `sim-rl`'s CEM) over a free bore profile,
  about ten radii at fixed depths, with the liner's μ and `μ_f` in stage A's bounds.
  - **Only physical knobs.** The mass damping, the settle's damping, the mesh and the step's safety factor are never
    in the search.
  - **A shape the mesh can resolve.** The depths are at least three elements apart on the 50k-class mesh, and the
    profile is at most 45° from the axis.
  - **The radii** stay between 1.70 m (8 % interference) and 3.0 m (0.2 m of liner at the pit wall). The mouth stays
    at 2.5 m, so the search cannot narrow the capture its training arrivals never test.
  - **It must beat stage A's design on the score** before its held-out run counts. If it wins by a wide margin, it is
    searched for an exploit first.
- **Held out** (decision 13): run once, on the frozen design, and reported against T1–T6:
  - arrivals: 8 and 12 m/s; 0.3 m off the axis; tilted 2°; drifting sideways at 1 m/s; all three of the last at once;
  - meshes: the 100k and 200k pockets, nominal arrival;
  - physics: wet, its friction halved; the liner's loss halved; nominal arrival.
  - **Passing** (decision 19):
    - T1, T3, T4, T5 and T6 on every case.
    - T2 on every case but the three at once, where it is reported. A band brakes at a nearly constant force, so a
      faster arrival goes deeper, not harder; a design that keeps 4 g only on its training arrivals is the overfit
      this run is for.
    - On the 100k and 200k pockets, the nominal's stopping depth and peak deceleration within 5 % of the 50k's, and
      T6's peak within 10 %. Passing T1–T6 alone would not show that the design is not tuned to the 50k's
      discretisation.
    - A failure is logged, and it spends the file: its cases are known now, so a redesign needs a new file from Jon.
  - **Jon owns the held-out file** and can change it before R4 starts. The sizing never runs it before the design is
    frozen. The run is logged with the design, the file's hash and the result, to a file that is only appended to,
    and committed.
  - This is the Goodhart guard: the search can tune itself to the training arrivals, and cannot see these.

## 9. Estimates, to be replaced by measurements

- **The energy.** At the mouth, ½ × 25 t × (10 m/s)² = 1.25 MJ. The funnel's bore narrows to the booster's radius
  about 2.2 m down, and until then the booster falls freely: it first touches the liner at about 11.9 m/s, carrying
  1.78 MJ. With gravity's work over the stop, the pocket takes about 2.4 MJ in all.
- **Why a band** (decision 9). A bore that grips all the way down brakes in proportion to how much of the booster is
  in it, so the force rises about linearly with depth and peaks at about twice its mean.
  - Under 4 g, a straight throat needs about 4.8 m of grip. The 7 m pit leaves about 4.0 m between first touch and the
    floor pad; using all of it, the peak is about 4.6 g.
  - A band of fixed length brakes at a nearly constant force once the base is past it. At 3 g it stops the nominal
    arrival in about 2.4 m, and a 12 m/s arrival (2.33 MJ at first touch) in about 3.2 m.
  - The cost: one ring of grip resists tilt less than a long throat. The held-out tilted arrivals test it.
- **The grip.** 3 g takes about 980 kN of friction: at `μ_f` = 0.5, 1.96 MN of normal force, a mean contact pressure
  of about 85 kPa over a 2 m band.
- **The spring-back** (decisions 10 and 11). As the booster slides, friction drags the band's liner down: a 2 m band is
  a shear spring of about 7 MN/m, displaced about 10 cm at 3 g. When the booster stops and grips, the spring pushes it
  back up. It rocks on the liner at about 2.6 Hz, rising at up to about 1.8 m/s, and about 20 cm. R3 measured
  3.03 Hz.
  - Only the liner's own loss damps it. Mass damping barely does, since the rocking mass is mostly the booster's: at
    α = 0.4 s⁻¹ and Ecoflex's viscosity the rocking is under 1 % of critical, and takes about half a minute to fall
    under 1 cm/s. At rest in 3 s takes about 10 %.
  - The cheap way to pass a test of it would be α of about 10 s⁻¹, a brake to the ground that no real pocket has.
    Hence decision 10.
  - 10 % of critical at 2.6 Hz is a viscous time of about 12 ms, some 40 times Ecoflex's. At the measured 3.03 Hz it
    is 10.6 ms, and R3 measured 10.3 % with it.
  - Kelvin–Voigt viscosity over-stiffens fast deformation, so the band's first contact will read stiffer than a real
    rubber's. R4 measures how much, against one catch at Ecoflex's viscosity.
- **Mass damping in the catch would cost little anyway.** The liner is bonded to the pit, so it cannot ride with the
  booster: its face shears about 10 cm and stops. At α = 0.4 s⁻¹ the loss would be about 0.1 % of the energy, not the
  5–6 % this section first said.
- **The liner** weighs about 170 t (152 m³). Its own weight is about 75 kPa at the bottom of the pit.
- **The stable step.** The tube's measured steps, scaled by element size over wave speed at the same ν: about 4 ms on
  a 10k-class pocket (32 cells around a 1.75 m band), and about 1.6 ms on a 100k-class one. The liner's viscosity
  shrinks it about five times, to about 0.7 ms at 10k. R3 measured 1.93, 1.05 and 0.86 ms: the vent's ring of short
  edges sets it. The viscosity takes 18 % off at 10k and 29 % at 50k, to 0.74 ms, and 44 % at 200k, to 0.36 ms
  (R4). A catch from the mouth to rest takes about 5 s, so about 7 000 steps at 50k.
- **Real time still looks easy.** A coupled step at 50k takes 210 µs of its 0.74 ms (R3). R5 measures the rest.
- **The sizing's cost.** A catch of 7 000 coupled steps at 50k takes about 1.5 s on CUDA, and a design's settle under
  half a second. Five training arrivals make about 8 s a design: each stage's thousand designs in about 2.5 hours.

## 10. Not decided here

- **Air**, beyond venting it (§4c).
- **The coupling inside the CUDA graph** (§6b), if a measurement asks for it.
- **`goodhart-gate` itself.** The sizing could move behind it once its open questions are settled (decision 13).
- **A proper rubber damping law** (a Prony series) in place of Kelvin–Voigt viscosity, which over-stiffens fast
  deformation (§9).
- **The booster's structural limit.** T2's 4 g is a proposal, not a figure for any vehicle.
- **The wgpu executor** (decision 7): whether it follows later.
- **Tet10**, after the catch.
- **The release, simulated** (decision 25): the band's shell segments opening, then the lift. A milestone after R4.
- **A pneumatic backing** behind the band, in place of the opening shell (§4d): lighter, softer, and a different
  catch.
- **The liner's own fatigue data.** T6's threshold and flaw size are estimates from other rubbers; the compound
  chosen would be measured, and its `T₀` would set T6.
