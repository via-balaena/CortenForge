# sim-soft Examples

Focused, single-concept demonstrations of the `sim-soft` soft-body
FEM crate (`sim/L0/soft/`) — SDF primitives + meshing, hyperelastic
constitutive laws, multi-element + multi-material assembly, penalty
contact, and the cf-design / mesh-sdf bridges that make the
layered silicone device cavity-fit workflow possible.

Each example writes static artifacts (PLY + JSON); Tier 4
contact-tier examples additionally render live in Bevy under
`CF_VISUAL=1` — see "Visualization convention" below. Per-example
READMEs document the locked numerical anchors (asserted by
`cargo run --release` exit-0). The
arc-level inventory at
[`sim/L0/soft/EXAMPLE_INVENTORY.md`](../../sim/L0/soft/EXAMPLE_INVENTORY.md)
covers strategy, ordering, and PR sequencing; this directory is the
executable proof.

## Examples by capability tier

Every example shipped per-commit is registered below. The
[inventory file](../../sim/L0/soft/EXAMPLE_INVENTORY.md) is the
source of truth for the row's tier assignment, capability shown,
and PR sequencing rationale.

### Tier 1 — SDF primitives + meshing (Phase 3 surface)

| Example | Concept |
|---------|---------|
| [`sdf/stress-test`](sdf/stress-test/) | The sim-soft SDF surface as one validation superset (rows 1–3 folded — one domain → one stress-test), three modules: **`sphere_eval`** — the `Sdf` trait contract on `SphereSdf` (analytic signed distance + unit gradient, documented `Vec3::z()` origin fallback, 11³ = 1331 grid sweep, FD-Eikonal diagnostic); **`hollow_shell`** — sharp-CSG `SphereSdf{1.0} \ SphereSdf{0.5}` via `DifferenceSdf` (book Part 7 §00 §01), z = 0 slice (49² = 2401 verts) with `signed_distance` + `active_branch` (branch-flip circle at `\|p\| = 0.75`); **`sdf_to_tet`** — `SdfMeshedTetMesh::from_sdf` BCC + Labelle-Shewchuk Isosurface Stuffing at the III-1 scene (`R = 0.1 m`, `cell_size = 0.02 m`, 6768 tets), closed boundary surface (1224 faces, Euler χ = 2) with bimodal `boundary_residual`. |

*Row 4 (`single-tet-stretch`) folded into the [`stretch/stress-test`](stretch/stress-test/) validator (module `single_tet`) alongside rows 5–6 — see Tier 2.*

### Tier 2 — Constitutive + multi-element (Phase 1–2 surface)

| Example | Concept |
|---------|---------|
| [`stretch/stress-test`](stretch/stress-test/) | The sim-soft uniaxial-stretch surface as one validation superset on the canonical compressible NH baseline (`μ = 1e5`, `Λ = 4e5` Pa, `ν ≈ 0.4`), rows 4–6 folded — one domain → one stress-test, a deliberate solver → constitutive → assembly ladder — three modules: **`single_tet`** (row 4, Tier 1) — the arc's first FEM-running example, `SkeletonSolver::step` (backward-Euler Newton with `NeoHookean`, no contact) on `SoftScene::one_tet_cube` with `θ = 10 N` along `+ẑ` on `v_3` and `v_0..v_2` Dirichlet-pinned; converges in 3 iters to `dz ≈ 9.69e-4 m` (~1 % strain) — a demonstration gate self-gating only that the solve converged (Newton `iter_count < budget` + `residual < tol`); the physical correctness (Dirichlet-pin enforcement, `+ẑ` displacement sign, `F = I` axis alignment, byte-for-byte trajectory) is lib-owned (`solver_convergence.rs::stage_1_traction_converges` + IV-1), the frozen-bit-pattern self-pin stripped; **`neo_hookean`** (row 5) — NH force-stretch curve across a 12-point traction-free uniaxial sweep on a single Tet4 (`F = diag(λ, λ_t, λ_t)` with `λ_t` from a 1-D inner Newton on the traction-free transcendental). Observed-only demonstration: the self-gates read the **real** `Material::first_piola` / `Material::energy` output — inner-Newton convergence, traction-free `P_22`/`P_33`, `P_11` monotonicity + sign, and sweep-in-domain (`max\|σ−1\|` below the live `validity()` bound). The closed-form `first_piola`/`energy`-vs-analytic correctness is lib-owned (`neo_hookean.rs`); the analytic overlay + 48 captured-bit self-pins were stripped, so the JSON + optional `uv run plot.py` matplotlib 2×2 panel carry the real observed curve only; **`multi_element`** (row 6) — Phase 2 multi-element FEM assembly under uniform Dirichlet stretch on a 27-vertex / 48-tet hex grid (`HandBuiltTetMesh::uniform_block(2)`) at `λ = 1.20`, one interior vertex free (3 iters, residual ~1e-14 N). Keeps the assembly oracle: per-tet `F = diag(λ, 1, 1)` for every one of the 48 tets with a bounded `P_11` uniformity spread (`0.0` Pa) + validity-in-domain + the Dirichlet-pin bit-equal invariant (pinned DOFs left untouched by the solve); quasi-static via `cfg.density = 0`. The per-tet `P_11`/`P_22`/ψ go to the JSON as **observed** values — their closed-form correctness is lib-owned (`neo_hookean.rs` + `tests/uniaxial_fem_coupon.rs`), the 10 captured-bit self-pins stripped. JSON-only traces under `out/<module>/`. |

### Tier 3 — Multi-material spatial fields (Phase 4 surface)

| Example | Concept |
|---------|---------|
| [`scalar-field/stress-test`](scalar-field/stress-test/) | The sim-soft `ScalarField` surface as one validation superset (rows 8–9 folded — one domain → one stress-test), two modules: **`layered`** — `LayeredScalarField` sharp CSG step over a 3-shell concentric `SphereSdf` partition (categorical `material_layer_id ∈ {0, 1, 2}` = three concentric rings via cf-view's tab10 heuristic; exact per-shell counts; `interface_flags`-all-false contract); **`blended`** — `BlendedScalarField` cubic-Hermite smoothstep between two Lamé regions (`MaterialField::with_interface_sdf` → `Mesh::interface_flags` per the IV-6 `\|φ(x_c)\| < L_e` rule; monotone μ gradient; bit-exact s=0/s=1 snap; three z-slab scalars `interface_flag` / `material_mu` / `smoothstep_weight`). |
| [`bonded/stress-test`](bonded/stress-test/) | The sim-soft bonded-multi-material surface as one validation superset (rows 10–11 folded — one domain → one stress-test): two solver-driven scenes whose shared-vertex (C⁰-continuous, no-slip) multi-material bodies are validated against a closed-form elasticity solution. **`bilayer_beam`** (row 10) — Phase 4 IV-3 bonded bilayer cantilever beam under tip load (`(0.5, 0.1, 0.1) m`, `(NX, NY, NZ) = (20, 8, 8)` → 1701 verts / 7680 tets); inline `HalfSpaceField` partitions tets into region A (`1×` Ecoflex, `z < H/2`) and region B (`2×` Decision J composite, `z ≥ H/2`). First Tier 3 solver-driven scene + first IV-2 shared-vertex displacement-continuity gate at production scale; tip displacement matches Euler-Bernoulli composite-beam analytic within 30 % at h/2 (Tet4 sub-`O(h²)` per IV-3); strict-between-uniform-bounds inequality as the IV-2-lens-β discriminator; y-slab axial-mid-plane PLY (`displacement_z` + `material_id`, `DISPLACEMENT_SCALE = 20×`). **`lame_shells`** (row 11) — IV-5 three-shell concentric hollow silicone sphere meshed via BCC + Labelle-Shewchuk on a `DifferenceSdf` of two `SphereSdf`s (`R_OUTER = 0.10 m`, `R_CAVITY = 0.04 m`, 6456 tets); 3-shell `MaterialField` per Decision J's `1× / 2× / 1×` symmetry; per-vertex radially-outward pressure traction (`f_v = pressure · n̂_v · A_v`, `LoadAxis::FullVector`) on the cavity surface, fixed Dirichlet pin on the outer surface; four Saint-Venant-averaged radial-displacement readouts (cavity-wall + per-shell) match piecewise-Lamé closed-form within 30 % at h/2; IV-2-lens-β strict-between gate runs three full solver passes; z-slab equatorial PLY (`material_id` + `radial_displacement`, `DISPLACEMENT_SCALE = 50×`). |

### Tier 4 — Penalty contact (Phase 5 surface)

| Example | Concept |
|---------|---------|
| [`soft-drop-on-plane`](soft-drop-on-plane/) | Drop-and-rest user-facing wrap — first PR2 example row + first user-facing demo of `sim-bevy-soft` (under `CF_VISUAL=1`). Soft sphere (`R = 1 cm`) released at `RELEASE_HEIGHT = 5 cm` falls under gravity onto a `RigidPlane(+ẑ, offset = 0)`; one-way `PenaltyRigidContact` (κ = 1e4 N/m, d̂ = 1 mm) damps penalty oscillation `~1300×` per step at backward-Euler `dt = 1 ms`, settling within 1000 steps. New quantitative gate vs the drop-and-rest fixture: COM-at-equilibrium height computed over `referenced_vertices` only (corrects the orphan-bias the fixture explicitly omits). PLY: 648-triangle deformed boundary mesh (no per-vertex scalars at quiescence). Bevy: 1000-frame trajectory replay at `10×` slow-mo + `RENDER_SCALE = 100×` (Bevy's default near plane is tuned for human-scale). |
| [`hertz-sphere-plane`](hertz-sphere-plane/) | Hertzian sphere ↔ plane analytical-validation gate — second PR2 example row. Soft sphere quasi-statically pressed against a `RigidPlane` by `F = 500 mN` axial; three refinement levels (`h = 3 / 1.5 / 0.75 mm`); contact-patch radius `a_FEM` matches the Hertz analytic within 20 % at h/4 with monotonic + Cauchy convergence (`a/R ≈ 0.18` ≪ small-strain limit). Fixture-local `κ = 1e3 N/m` (10× softer than default) lifts the multi-vertex-engagement threshold over the row's `cell_size`. **`δ_FEM` is structurally unreachable in the penalty regime** (penalty's d̂-band caps elastic compliance — Phase H IPC's logarithmic barrier `−κ log(d/d̂)` recovers the rigid limit), so only `a_FEM` is asserted. PLY with per-vertex `contact_force_z`, three-section JSON (scalars + per-active-vertex + 200-point Hertz analytic for matplotlib overlay), Bevy with concentric coral `a_FEM` / white `a_Hertz` annulus rings on the rigid plane reading the `rel_err_a` gap visually. |
| [`compressive-block`](compressive-block/) | Bilateral-compression `PenaltyRigidContact` user-facing wrap — third PR2 example row. Soft cube (`L = 1 cm`) compressed by a descending rigid plane against a bottom-face Dirichlet pin (mixed BC: bottom full-pin + sides free + top z-contact); three refinements (`n ∈ {2, 4, 8}` → `48 / 384 / 3072` tets); fixture-local `(d̂, δ) = (10 μm, 50 μm)` override via `with_params` keeps the cold-start Newton step below the tet-inversion threshold. Headline gate is the two-bound bracket `F_us ≤ F_R_FEM ≤ F_strain` (mixed BC has no clean closed form; `F_us = E·A·ε` and `F_strain = M_c·A·ε` with `M_c = λ + 2μ` are the pure-BC limits); finest `F_R` sits at 7.6 % rel-pos in `[E, M_c]` (Saint-Venant boundary-layer regime — most cube interior is uniaxial-stress). Cauchy ratio `0.43`. PLY with per-vertex `contact_force_z`, JSON + matplotlib F-vs-ε scatter, Bevy with `VIZ_AMPLIFY = 50×` displacement amplifier + plates positioned flush against the amplified cube faces. |
| [`contact-force-readout`](contact-force-readout/) | Per-active-pair contact readout via the `PenaltyRigidContact::per_pair_readout` foundation patch — fourth PR2 example row. Inherits row 14's compressive-block scene + fixture-local `(d̂, δ)` override at single n=8 refinement. Headline accessor-vs-manual gate: `−Σ readouts.force_on_soft.z` bit-equivalent at rel-tol 1e-12 to the row-14-style inline manual reconstruction. The public surface decouples future rows (row 20's scan-derived rigid primitive) from per-shape closed-form code — any `impl Sdf` flows through. PLY with per-vertex `contact_pressure` (Pa, uniform per-pair area approximation `A_top / n_active`); JSON with per-active-pair `(v, x, y, sd, force_x/y/z, pressure)`; matplotlib top-down patch scatter showing the Saint-Venant boundary-layer pressure pattern (interior `~6×` higher than corners under mixed BC). |

### Tier 5 — Bridges + extensions (silicone-device path)

| Example | Concept |
|---------|---------|
| [`sdf-bridge/stress-test`](sdf-bridge/stress-test/) | The sim-soft SDF-bridge surface as one validation superset (rows 15–16 folded — one domain → one stress-test): both directions of the `cf_design::Sdf` trait interop spine (the example counterpart to `sim/L0/soft/src/sdf_bridge/`). **`mesh_scan`** (row 15, scan→design) — `mesh_sdf::Signed<TriMeshDistance, PseudoNormalSign>` satisfies `cf_design::Sdf` (PR3 F2); 12-tri programmatic cube round-tripped through a runtime-written binary STL (no checked-in asset); closed-form L∞-ball anchors at face / edge / vertex / interior probes via `&dyn cf_design::Sdf`; 17³ = 4913 bulk grid PLY with `signed_distance` + `inside_raycast`, the `PseudoNormalSign` inside-set proven equal to the closed cube by per-point set-equality (`raycast_inside = 9³ = 729`, divergence `= 729 − 343 = 386` as closed-form identities, not captured counts). **`solid_to_sim`** (row 16, design→sim) — a typed `cf_design::Solid` body (`Solid::sphere(R_OUTER).subtract(Solid::sphere(R_CAVITY))`) drives `SdfMeshedTetMesh::from_sdf` via the F1+F3 bridge through one `&dyn cf_design::Sdf` coercion; geometry identical to row 11 (single-material, `skeleton_default = uniform(1e5, 4e5)`); HEADLINE A bit-exact bridge-equivalence vs `DifferenceSdf<SphereSdf>` baseline (`equals_structurally` + `EXACT_TOL = 0.0`); single-material Lamé cavity-wall readout within 30 %; mesher-version-robust structural count invariants (absolute counts unpinned, like row 11); z-slab PLY with `radial_displacement`. |
| [`material/stress-test`](material/stress-test/) | The sim-soft material-reference surface (row 19 relocated into the standardization layout — singleton `material` domain, module **`material_table`**): engineering-grade Smooth-On platinum-cure silicone Lamé pairs + density via PR3 F4's `silicone_table.rs` const module. Iterates 7 `pub const SiliconeMaterial` entries (`{Ecoflex 00-10/20/30/50, Dragon Skin 10A/20A/30A}`), dispatches each via `SiliconeMaterial::to_neo_hookean()` (`const` bridge into the `Material` trait surface), probes at `F = diag(2.0, 1, 1)` (the data-sheet `σ_100 = 100% engineering strain` anchor). Rule-B **`demo`** — asserts nothing; the printed 7×material table + JSON IS the artifact. Constitutive correctness is lib-owned: the closed-form `first_piola`/`energy` value + `P_22 == P_33` symmetry + rest-config zero live in `neo_hookean.rs`'s tests, and the `λ = 4μ` (ν = 0.40) + hardness-ordering invariants in `silicone_table.rs`'s tests (the pre-Rule-B closed-form mirrors + 21 captured-bit self-pins were stripped). JSON-only per `feedback_visual_pass_collapses_for_json_rows`; no solver/mesh. |

## Visualization convention

Examples split by tier per
[`EXAMPLE_INVENTORY.md`](../../sim/L0/soft/EXAMPLE_INVENTORY.md)
§Visualization convention:

- **PLY + JSON** for static math-pass-first artifacts (Tiers 1, 2,
  3, 5, 6). Open in [`cf-view`](../../cf-viewer/) — the workspace's
  unified Bevy-CLI viewer with auto-discovered per-vertex scalars
  and auto-colormap detection. Per-example READMEs call out the
  scalar to pre-select and the canonical visual. Some rows ship
  JSON-only — the table or curve IS the artifact, no spatial render
  is meaningful: the [`stretch/stress-test`](stretch/stress-test/)
  modules (`single_tet`, `neo_hookean`, `multi_element` — rows 4–6,
  Tiers 1–2) write JSON-only traces to `out/<module>/`, and
  [`material/stress-test`](material/stress-test/)'s `material_table`
  (row 19, Tier 5) is likewise JSON-only (per
  [`feedback_visual_pass_collapses_for_json_rows`](../../.claude/projects/-Users-jonhillesheim-forge-cortenforge/memory/feedback_visual_pass_collapses_for_json_rows.md)).
- **Bevy `CF_VISUAL=1` opt-in** for contact dynamics (Tier 4).
  Headless asserts + PLY emit always run; setting `CF_VISUAL=1`
  additionally spawns the Bevy app via
  [`sim_bevy_soft::SoftBodyVisualPlugin`](../../sim/L1/sim-bevy-soft/src/plugin.rs)
  for trajectory replay (`soft-drop-on-plane`) or static-state
  rendering (`hertz-sphere-plane`, `compressive-block`,
  `contact-force-readout`).

`feedback_visible_contacts` is the hard requirement that lands
contact-tier examples in Bevy. Pure SDF / constitutive / multi-
material / bridge / synthesis examples are static.

## Layout convention

**Standardization target (migration in progress).** Each implicit domain
folds into ONE headless `stress-test` validation superset — the
validation-consistency arc's "one domain → one stress-test" shape, mirroring
`examples/mesh/<domain>/stress-test/`:

```
examples/sim-soft/<domain>/stress-test/
├── Cargo.toml     # [package].name = "example-<domain>-stress-test"
│                  # [package.metadata.cortenforge] example_kind = "validator"
├── README.md      # museum-plaque (template per `examples/mesh/README.md`)
├── src/main.rs    # dispatcher: one module per folded example, each run()
└── out/           # gitignored (**/out/); generated PLY / JSON artifacts
```

Migrated so far: `sdf/stress-test` (rows 1–3 — `sphere-sdf-eval` +
`hollow-shell-sdf` + `sdf-to-tet-sphere`), `stretch/stress-test` (rows 4–6 —
`single-tet-stretch` + `neo-hookean-uniaxial` + `multi-element-stretch`),
`scalar-field/stress-test` (rows 8–9 — `layered-scalar-field` +
`blended-scalar-field`), `bonded/stress-test` (rows 10–11 —
`bonded-bilayer-beam` + `concentric-lame-shells`), `material/stress-test`
(row 19 — `silicone-material-table`, a singleton domain), and
`sdf-bridge/stress-test` (rows 15–16 — `mesh-scan-as-solid` +
`solid-to-sim-soft`). The remaining examples still use
the pre-standardization flat crate `examples/sim-soft/<name>/` with name
`example-sim-soft-<name>`; they migrate domain-by-domain. Names are dash-case,
matching the rest of the workspace.

## Cadence

Two-pass review per example (per `feedback_one_at_a_time` and
`feedback_one_at_a_time_review`):

1. **Numbers pass (Claude)** — runs the example, verifies the
   numerical anchors. For static-artifact examples authored under
   `feedback_math_pass_first_handauthored`, anchors are
   `assert_relative_eq!` calls in `src/main.rs` and a clean exit-0
   IS the correctness signal.
2. **Visuals pass (user)** — opens the PLY in cf-view (or watches
   the Bevy playback) to confirm the visual matches expectations.

Examples are reviewed individually before the next one lands.
Multiple examples bundle into one PR per
`feedback_pr_size_ci_economics`.
