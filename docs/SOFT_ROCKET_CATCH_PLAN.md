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

Proposed here, for Jon to confirm or change:

5. **Vented.** The air is not modelled, and the pocket is built so that it need not be (§4c).
6. **The coupling runs on the host, at f64, after each step** (§6b). It moves into the step's CUDA graph only if a
   measurement asks for it.
7. **The CPU and CUDA executors carry the catch.** The wgpu executor (`sim-gpu`, the Mac's) does not follow for now:
   the new trait methods refuse on it, by name.
8. **Tet4 throughout.** Tet10 comes after the catch, as decided: the element and the physics do not change in the
   same step.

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

Starting values. §8's sizing sets the four marked †.

- **A rigid pit**: a concrete silo of radius 3.2 m and depth 7 m. The liner is bonded to its wall and floor, so the
  nodes there are held.
- **The liner's bore**, from the top:
  - the mouth: radius 2.5 m, 0.65 m of clearance around the booster;
  - the funnel: narrowing to the throat over 2.5 m, a half-angle of 17° †;
  - the throat: radius 1.75 m †, 0.10 m (5.4 %) inside the booster, straight down to the floor pad;
  - the floor pad: 0.8 m thick, with a vent of radius 0.8 m at its centre (§4c).
- **The material**: Yeoh at `C₂ = 0` (neo-Hookean), μ = 0.3 MPa †, ν = 0.49 (the tube's case 0), ρ = 1100 kg/m³, and
  the Kelvin–Voigt viscosity at Ecoflex 00-30's `η/μ` to start. Friction `μ_f` = 0.5 †.
- **Why those values are plausible.** The tube's case 0, at 10 % interference with free walls, reads a contact
  pressure of 0.124 μ. The catch needs a mean of about 38 kPa over 3 m of grip (§9), an eighth of 0.3 MPa. A liner
  bonded to a rigid wall is stiffer than a free tube, and 5 % interference is half of 10 %, so the starting point is in
  range. The sizing finds where.

### 4b. The mesh

- **A revolved structured mesh**, generalizing `fixtures::tube::Tube`. A quadrilateral mesh of the cross-section in
  `(r, z)` has two blocks, the wall and the floor pad, with the same nodes on the line they share. It is turned
  through `n_θ` cells, and each cell is split into six tetrahedra around one diagonal, as `Tube`'s are, so shared faces
  match. Nodes lie exactly on circles, as the tube's do.
- **The vent keeps the centre open**, so no element meets the axis.
- **Three sizes**, in the spirit of the tube's 10k, 50k and 100k, fixed before any catch is run.
- **Checks**: every element positively oriented; the smallest dihedral angle and the largest aspect ratio reported
  for each size; the held nodes exactly those on the pit.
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

## 6. The coupling

### 6a. The scheme

The booster is a rigid body. Its pose (the centre of mass's position and the orientation) is known at whole steps,
and its velocity and angular momentum at half steps, as the nodes' are. Each step `n`, from `t` to `t + Δt`:

1. **Predict** the booster's pose at the step's end, `P̃ₙ₊₁`, from its velocity, gravity, and the pocket's force on it
   over the step before, `Fₙ₋₁` (zero before the first contact).
2. **The soft step**, with the booster at `Pₙ` and `P̃ₙ₊₁`. The contact phase puts each penetrating node back on the
   booster's surface at `P̃ₙ₊₁`, as it puts them on the mandrel now.
3. **Read the step's contact totals**: the resultant `Fₙ` on the nodes and its moment `Mₙ` about the centre of mass.
   Every executor already forms these each step, in the fixed f64 tree (`reduce::tree_sum`, the CUDA plan's
   decision 4). The booster gets their negatives.
4. **Advance the booster**: `v_{n+½} = v_{n−½} + Δt (g − Fₙ / m_b)` and `x_{n+1} = x_n + Δt v_{n+½}`. The angular
   momentum takes `−Mₙ Δt`, and the orientation turns by the angular velocity over the step, renormalized.

- **Momentum is exact, up to rounding.** Each step the nodes gain `Fₙ Δt` and the booster loses it. This holds where
  the contacting nodes are free: the force a constraint carries goes to the ground, not the booster. In the pocket,
  every node the booster can touch is free.
  - The angular momentum about any fixed point is exact too, because the moment is taken with each node where it was
    at the step's start. The central difference keeps `Σ m xₙ × vₙ₊½` up to `Δt Σ xₙ × fₙ`, and the booster loses
    exactly that.
- **Where it is approximate.** The pocket met the booster at `P̃ₙ₊₁`, but the booster ends at `Pₙ₊₁`, which differs
  by `Δt² (Fₙ − Fₙ₋₁) / m_b`. Predicting with the step before's force leaves the change in the force over one step,
  not the force.
  - Without the prediction the gap would be `Δt² Fₙ / m_b`: at the catch's loads (F ≈ 660 kN, Δt ≈ 4 ms) about
    0.4 mm a step, between the pocket's surface and the booster's.
  - **That is a matter of where the surface is, not of energy.** This section first said the pocket would take energy
    the booster never gave up, some 3 % of the catch's. R2 measured otherwise (§7). Without the prediction, the
    bounce's energy, its contact time and its rebound are the same to five figures. The nodes meet the booster again
    at each step's start, so the gap does not build up.
- **Within a step, the kinematic law treats the booster as infinitely heavy.** Against nodes of about 10 to 90 kg
  (an estimated 170 t liner over 2 000 to 20 000 nodes), a 25 t booster is close to that, and the gap above is what it
  costs.

### 6b. Where it runs

- **On the host, at f64, after each step** (decision 6).
  - The host code is the same for every executor. Given the same contact totals, the booster's poses come out
    identical, so the CPU and CUDA executors stay bit for bit.
  - The cost is one read a step, which waits for the step to finish: 13 to 39 µs a step on the tube's three meshes
    (§7, R2).
- **Real time leaves room for that read.** At full scale the stable step is far longer than the tube's: about 4 ms on a
  10k-class pocket, by §9's estimate, against the tube's 85.6 µs. The CUDA executor takes about 70 µs a step at 10k,
  and the read adds at most 39.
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
  - The damping loss split into its two parts, mass damping and the material's viscosity. Mass damping is damping to
    the ground: on the nodes that ride with the booster it acts as a brake that no real pocket has, so §8 caps its
    share. Left for R4, where T5 reads it.
  - The booster's state every step: pose, velocity, acceleration and the pocket's force on it
    (`Stepper::body_samples`).

## 7. Milestones and their gates

| | Milestone | Gate |
|---|---|---|
| R1 | Gravity in the soft body (§5) | With `g = 0`, `cpubase` word for word. With `g` on, the CPU and CUDA executors bit for bit. A laterally confined column under its own weight settles to the oracle's top displacement, `ρ g H² / (2 (λ + 2μ))`, within 1 % on the finest mesh, at a strain of at most 1 %. The energy balance closes as before |
| R2 | The coupling (§6) | The integrator alone: free flight is the exact parabola at the steps, to rounding, and an axisymmetric body's torque-free precession matches the analytic solution. Momentum: a booster striking a free-floating block (no gravity, no damping, nothing held) leaves the total momentum within 10⁻⁵ of the booster's at f32. The bounce: a flat base dropped frictionless on a confined pad (narrower than the base, far lighter than the booster, elastic, no damping; uniaxial strain, at most 1 %) stays in contact for `π √(m_b / k)`, with `k = (λ + 2μ) A / h`, and rebounds at its impact speed, both within 2 %. In the bounce, the booster's books: its change in kinetic and potential energy plus the obstacle work, within 1 % of its kinetic energy at impact. The CPU and CUDA executors bit for bit on a coupled run. The read's cost measured |
| R3 | The geometry (§3, §4) | The booster's baked field against its exact formula at the grid points. The pocket's mesh checks (§4b). The pocket settles under gravity (§5) at each size with no inverted element; its sag reported. The stable step at each size measured |
| R4 | The catch, sized (§8) | §8's targets on the nominal arrival, then the held-out arrivals reported once |
| R5 | Drawn live | The catch, from engine cut to rest, in a Bevy app beside `tube-live`, at simulated over wall time of at least 1 on the 4070 Ti at the chosen size. The booster's speed, its deceleration in g and its depth are on screen, and the liner is coloured by contact pressure |

### Status (2026-12-13)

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

## 8. The sizing (R4)

- **The targets, fixed before the first catch is run.** These are proposals; Jon fixes them.
  - **T1, it stops**: the booster comes to rest with its base above the floor pad, or reaches the pad at 1 m/s or
    less.
  - **T2, gently enough**: its deceleration, averaged over 10 ms, peaks at 4 g or less.
  - **T3, no rebound**: once stopped, it never rises faster than 0.5 m/s, and within 3 s it is at rest (under
    1 cm/s) inside the pocket.
  - **T4, held**: at rest, the pocket's vertical force on it equals its weight within 1 %.
  - **T5, valid**: no inverted element; the liner's largest principal stretch at most 2; the energy balance closes;
    and mass damping removes at most 5 % of the booster's 1.25 MJ.
- **The variables and their bounds, fixed before too**: the funnel's half-angle, 5–25°; the throat's interference,
  1–8 % of the radius; the liner's μ, 0.1–1 MPa; the friction `μ_f`, 0.3–0.8.
- **Sized on the nominal arrival only**: 10 m/s, on the axis, upright, on the 10k-class mesh.
- **Held out**: arrivals the sizing never sees, run once, after the design is fixed, and reported against T1–T5:
  - 8 and 12 m/s;
  - 0.3 m off the axis;
  - tilted 2°;
  - drifting sideways at 1 m/s;
  - all three of the last at once.

  This is the Goodhart guard: the sizing can tune itself to the nominal arrival, and cannot see these. Jon owns the
  set, and can change it before R4 starts.
- **Then the finer meshes.** The chosen design runs at the 50k and 100k-class sizes, to show its readings converge.

## 9. Estimates, to be replaced by measurements

- **The energy at the mouth**: ½ × 25 t × (10 m/s)² = 1.25 MJ. Braking over a distance `s` needs a mean force of
  `1.25 MJ / s + m_b g`:

  | Grip | Mean force | Net deceleration |
  |---|---|---|
  | 2 m | 870 kN | 2.6 g |
  | 2.5 m | 745 kN | 2.0 g |
  | 3 m | 662 kN | 1.7 g |

- **The grip.** At `μ_f` = 0.5, 662 kN of friction needs 1.3 MN of normal force: over 3 m of bore engaged around the
  booster, a mean contact pressure of 38 kPa.
- **The liner** weighs about 170 t (152 m³). Its own weight is about 75 kPa at the bottom of the pit.
- **The stable step.** The tube's measured steps, scaled by element size over wave speed at the same ν: about 4 ms
  on a 10k-class pocket (32 cells around a 1.75 m throat), and about 1.6 ms on a 100k-class one. A catch from engine
  cut to rest takes about 5 s, so 1 000 to 3 000 steps.
- **Real time looks easy.** At these steps, the CUDA executor's 70–150 µs a step is a tenth or less of the time
  allowed, so a finer pocket than the tube's 100k may still run in real time. R3 measures the step, and R5 the rest.
- **Mass damping.** At the tube's recipe scaled to the pit (ξ = 0.05 at its shear period), α is about 0.4 s⁻¹. On
  some 20 t of liner riding with the booster at 5 m/s, that is about 40 kN of brake, 5–6 % of the friction's. That is
  why T5 caps it, and why R4 may lower α.

## 10. Not decided here

- **Air**, beyond venting it (§4c).
- **The coupling inside the CUDA graph** (§6b), if a measurement asks for it.
- **Whether the sizing runs through `goodhart-gate` itself**, or through the pre-registration above alone. The gate
  was meant for performance tuning. A design sweep over four variables is small, but it is still an optimizer aimed at
  the sim's own readings.
- **The booster's structural limit.** T2's 4 g is a proposal, not a figure for any vehicle.
- **The wgpu executor** (decision 7): whether it follows later.
- **Tet10**, after the catch.
