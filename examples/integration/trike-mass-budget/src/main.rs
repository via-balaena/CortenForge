//! The trike's mass budget, **derived from geometry** instead of typed.
//!
//! `cf-vehicle` takes a mass budget and derives every load from it, but the
//! budget itself was five hand-typed estimates. This example is the other
//! half: it takes the vehicle [`cf_trike`] defines and composes a budget out
//! of [`mass_properties`], so the numbers come from shapes.
//!
//! Run with: `cargo run --release -p example-trike-mass-budget`, and add
//! `--out <dir>` to write one STL per part plus an assembled one.
//!
//! # The layering this preserves
//!
//! `cf-vehicle` declares **no dependencies at all** — it stays geometry-free
//! and takes a budget — and this arc does not give it one. `cf-trike` knows
//! nothing about loads. This crate is the composition point.
//!
//! # What the oracles check
//!
//! 1. Every part's grid-integrated mass against its **closed form**, which is
//!    arithmetic on the same dimensions and never touches the integrator.
//!    ⚠ It does **not** catch a wrong dimension: the formula and the solid
//!    share the radius, so a wrong one moves both and the check stays
//!    satisfied.
//! 2. Wheelbase, track and rolling radii **read back out of the joint
//!    anchors** — placement is a chain of anchors and one mis-typed offset
//!    moves a contact patch.
//! 3. That **every weld joins metal that touches**. A part welded in the joint
//!    graph can float in space with every other check green; ten did.
//! 4. That the rear wheel is not **inside** the frame, and that the steering
//!    **turns** without the tyre entering a frame member.
//! 5. That the assembly **simulates**: it builds, steps without diverging, and
//!    holds its welds to tens of microns.
//! 6. The composed mass, centre of gravity and rollover threshold, pinned.

#![allow(clippy::too_many_lines)]

use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use cf_assembly_checks::member_load::{LoadCase, MassMap, MassPoint, MemberLoad, member_loads};
use cf_design::mechanism::mass::mass_properties;
use cf_design::{Aabb, IndexedMesh, Mechanism, Part};
use cf_trike::{
    FRONT_RADIUS_MM, PartMetrics, REAR_RADIUS_MM, ROOT_PART, TRACK_MM, Trike, WHEELBASE_MM,
};
use cf_vehicle::analysis::rollover_threshold_g;
use cf_vehicle::{CorneringLoads, MassItem, StaticLoads, TrikeSpec};
use mujoco::types::MJ_NEQDATA;
use mujoco::{DisableFlags, MjData, MjModel};
use nalgebra::{Point3, UnitQuaternion, Vector3};
use sim_bridge::validation::{max_or_nan, min_or_nan};
use sim_bridge::{
    body_id, body_ipos, body_pos, body_xmat, body_xpos, dim, eq_name, forward_checked, joint_id,
    step_checked,
};

/// How far a grid-integrated mass may sit from its closed form.
///
/// Set just above the worst part measured — currently 0.350% on `seat_back`,
/// a 6 mm panel reclined 45 degrees — so a coarsened cell trips it rather
/// than passing quietly. ⚠ A changed *dimension* does not
/// trip it — see the note on oracle 1.
const MASS_TOLERANCE: f64 = 0.005;
/// How far the composed budget may drift before the pins below fire.
///
/// Loose enough to survive a last-ulp libm difference between platforms,
/// tight enough that any real change of geometry is caught: 1e-6 of 100 kg is
/// 0.1 g, and 1e-6 of 0.3 m is 0.3 µm.
const PIN_TOLERANCE: f64 = 1e-6;
/// Parts the plan is expected to produce.
///
/// ⚠ Asserted because every oracle below walks a collection, and a walk over
/// an empty one passes without doing anything. An empty `Mechanism` builds
/// happily — `validate` skips the orphan check below two parts — so nothing
/// upstream would object.
const EXPECTED_PARTS: usize = 34;
/// Welds in the assembly. The list adds to the constant, which is the point of
/// writing it out:
///
/// ```text
///  3  frame_cross and both diagonals    onto frame_spine
///  2  both towers                       onto frame_cross
///  2  each upper wishbone's aft leg     onto its fore leg
///  3  all three tyres                   onto their rims
///  1  swingarm_r                        onto swingarm
///  2  both steering arms                onto their uprights
///  7  seat_cross onto the spine, four rails onto seat_cross, and the pan
///     and back panels onto their rails
///  2  rider_torso onto seat_back, rider_legs onto rider_torso
/// --
/// 22
/// ```
///
/// ⚠ An earlier version named ten of the twenty-two and read as the whole
/// list. ⚠⚠ And the first attempt at THIS list was also wrong — it put the
/// seat members onto the spine (only `seat_cross` is) and then counted the
/// panels twice. A count in prose beside a count in code is worth nothing
/// unless the prose is derived from the code, which this was, by extracting
/// every `JointKind::Fixed` and its parent.
const EXPECTED_WELDS: usize = 22;

/// Loops the joint tree cannot hold: the tie rod's far end, and the upper
/// ball joint on each wishbone.
///
/// ★ A double wishbone **is** a loop. The upright is held by two arms and a
/// tree gives it one parent, so the second arm closes through a constraint.
const EXPECTED_LINKAGES: usize = 3;
/// Degrees of freedom in the **tree**: the free body, three wheels spinning,
/// the swingarm, the tie rod's near rod end (a ball, worth three), four
/// wishbones swinging, and each upright on its lower ball joint (three each).
///
/// ⚠ Not what the machine has. The three linkages take nine back, so the
/// trike really has fourteen — the twelve it had, plus a bump degree of
/// freedom at each front wheel.
const EXPECTED_DOF: usize = 23;
/// Members welded into the frame, whose grid cost is compared: spine,
/// cross-member and the two diagonals.
const WELDED_FRAME_MEMBERS: usize = 4;
/// How far to move the heaviest item's centre of mass when probing how much
/// of the answer is a choice rather than a measurement.
const CG_PROBE_MM: f64 = 50.0;
/// Road performance tyre on dry asphalt.
///
/// ⚠⚠ **The verdict turns on this number, and 1.0 is the conservative end.**
/// The machine slides before it tips only while µ stays under the rollover
/// threshold, which the run prints beside it — so read the two together rather
/// than trusting the verdict alone. A modern performance tyre runs 1.0-1.3 dry
/// and a semi-slick goes past it, which makes "slides before it tips" a claim
/// about the tyre as much as about the vehicle.
///
/// ⚠ Deliberately NOT restating the threshold here. A number copied into prose
/// beside the code that computes it is a number that rots: an earlier draft of
/// this very comment said 1.27, and correcting the tyre densities moved it to
/// 1.40 in the same session.
///
/// ⚠ It read "polyurethane on asphalt, at the optimistic end of 0.6-1.0" until
/// the re-base fitted real pneumatic tyres and left the justification behind.
/// Same value, inverted meaning: 1.0 was the optimistic end for cast PU and is
/// the pessimistic end for a road tyre.
const TYRE_MU: f64 = 1.0;
/// Default meshing tolerance for `--out`, in millimetres.
///
/// ⚠ This is for *looking at* the vehicle, not for printing it. The tolerance
/// is a cell size and the vehicle is 2.65 m long, so a fine cell turns the
/// assembly into an enormous STL — the figures this doc used to quote were
/// measured on the 1.25 m rideable trike and are not re-measured here.
/// Override with `--tolerance` when a wall section matters.
const STL_TOLERANCE_MM: f64 = 4.0;
/// Floor for the refinement in [`export_stls`]. A part still empty here has a
/// feature finer than a third of a millimetre and wants saying so, not
/// halving again.
const MIN_STL_TOLERANCE_MM: f64 = 0.25;

/// How far an exported mesh may sit from the part's closed-form volume.
///
/// ⚠ The mesh is what gets MANUFACTURED, and a cell-size tolerance thins a
/// slender part rather than deleting it. Measured at the 4 mm default:
/// `frame_spine` exported at 8.7% of its volume, `tie_rod` at 4.6% — both with
/// thousands of faces, so an "is it empty" check passed them. Grid integration
/// agrees with the closed form to ~0.1% at every cell size tried, so the closed
/// form is the referent and the mesh is the thing on trial.
const STL_VOLUME_TOLERANCE: f64 = 0.05;

/// Signed volume of a closed triangle mesh, by the divergence theorem.
fn mesh_volume_mm3(mesh: &IndexedMesh) -> f64 {
    mesh.faces
        .iter()
        .map(|f| {
            let a = mesh.vertices[f[0] as usize].coords;
            let b = mesh.vertices[f[1] as usize].coords;
            let c = mesh.vertices[f[2] as usize].coords;
            a.dot(&b.cross(&c))
        })
        .sum::<f64>()
        / 6.0
}

/// How far a linkage may let the two points it holds drift apart, at its
/// **worst step**, not its last.
///
/// ⚠ This was 1.0 mm and sampled only the final step, and both halves of that
/// were wrong. The gate read 0.34 mm at step 50 while the same run reached
/// 15.19 mm at step 1131 and 31.87 mm by step 16958 — a single sample cannot
/// support "it is supposed to hold them together". Measured now, with the
/// contact set the run is supposed to have and the mass matrix coupled:
/// **0.0000002 mm** over 20 000 steps, gravity on or off. 10 um is five
/// orders of margin over that and still four under anything that has ever
/// gone wrong here.
const MAX_LINKAGE_GAP_MM: f64 = 0.01;

/// How far a part's geometry may sit from its own solid in the physics model.
/// Measured at 0.00 mm once every part declares its joint origin.
const MAX_GEOM_DISPLACEMENT_MM: f64 = 0.5;

/// Voxel resolution for the simulation check. Coarse on purpose: this asks
/// whether the assembly is simulable, not what it collides with, and 8 mm cost
/// four times as long for the same answer.
const SIM_RESOLUTION_MM: f64 = 20.0;
/// Steps to take. Long enough for an unstable model to diverge.
///
/// ⚠ 50 was not. At 0.5 ms a step that is 25 ms, and the linkage defect this
/// gate was built to catch peaked at step 1131 and again at 16 958 — both
/// invisible from step 50. Without the collision set the assembly was never
/// meant to have, 4 000 steps cost well under a second.
const SIM_STEPS: usize = 4_000;
/// How far a welded body may move **in the root's frame**. Measured at 0.0 um.
///
/// ⚠ **This is a STABILITY check, not a rigidity one, and the difference is
/// worth stating.** A welded body has no joint between it and the root, so its
/// offset in the root's frame is constant by construction — every mutation that
/// breaks that (emitting a joint for a weld, re-declaring a weld as a hinge)
/// changes the dof or weld COUNT, and those gates fire first. What is left for
/// this one to catch is a rigid chain that wanders anyway: an unstable solve.
///
/// ⚠ Held at 10 um rather than the 1 mm it carried while the measurement still
/// included the root's rotation. A tolerance three orders above the quantity it
/// bounds is not a gate.
const MAX_WELD_DRIFT_MM: f64 = 0.01;
/// Full steering lock, in degrees.
///
/// ⚠ A figure typed here, not read off the model: the uprights turn on ball
/// joints, which carry no range, so nothing in the mechanism declares a lock.
const STEER_LOCK_DEG: f64 = 34.0;
/// Pairs that are SUPPOSED to share space, the share measured when each was
/// allowed, and why it is not a defect.
///
/// ⛔⛔ **An allowance, not a blanket.** `MAX_NODE_OVERLAP` was calibrated on a
/// scan that could not see `seat_pan` at all — the 6 mm panel meshed to nothing
/// at the 6 mm probe the example then used — so "deepest 5.9%" was a statement
/// about what the probe could read, not about the vehicle. With a probe that
/// resolves the pan, two pairs sit above the threshold and both are legitimate:
/// the crate's own doc says a rider's torso and thigh are *supposed* to overlap
/// at the hip, and two members are supposed to meet at a node.
///
/// ⚠ Each is PINNED. A new pair going over fires, an allowed one getting worse
/// fires, and an allowed one that is no longer over fires too — a stale
/// allowance is how a list like this decays back into a blanket.
const ALLOWED_OVERLAPS: &[(&str, &str, f64, &str)] = &[
    (
        "seat_pan",
        "rider_torso",
        0.297,
        "a torso stands in as a 170 mm capsule, which engulfs part of a 6 mm \
         pan without the rider being inside the seat — the pose is checked \
         properly by cf-trike's share_behind gates, which measure which SIDE \
         of the panel face the body is on",
    ),
    (
        "arm_upper_l_aft",
        "upright_l",
        0.061,
        "they meet at the upper ball joint: two hops apart in the graph, \
         adjacent by construction",
    ),
    (
        "arm_upper_r_aft",
        "upright_r",
        0.056,
        "the mirror of the pair above. ⚠ BOTH are declared even though only \
         the left currently reads over the threshold — they measure 6.05% and \
         5.53%, straddling it. The geometry is mirrored; what differs is where \
         the probe grid happens to land on each solid, and leaving the right \
         one undeclared would let that noise decide whether the gate fires",
    ),
];
/// How much worse an allowed overlap may get before the gate fires.
const ALLOWED_OVERLAP_DRIFT: f64 = 0.15;
/// Where the architecture wants the centre of gravity, longitudinally.
///
/// ★ 55 % of the wheelbase back from the front axle — the Porsche-balanced
/// 45/55 that the rollover table says is affordable at a 240 mm cg and a
/// 1750 mm track, and not before.
const TARGET_CG_X_M: f64 = cf_trike::WHEELBASE_MM / 1000.0 * 0.55;
/// And how low it has to sit for that balance to clear a mu of 1.5.
const TARGET_CG_Z_M: f64 = 0.240;
/// Mesh tolerance for the steering-clash probe.
const STEER_PROBE_MM: f64 = 6.0;
/// Mesh tolerance for the interpenetration scan.
const PAIR_PROBE_MM: f64 = 5.0;
/// What share of a part may be inside another and still count as node contact.
///
/// ★ **Extent is the discriminator, not adjacency** — measured on this
/// assembly, parts meeting at a shared node ran 2-36 points while true
/// interpenetration ran 257-6735. Two orders of magnitude apart.
///
/// ⚠ Graph distance looked like it should work and does NOT: six of the eight
/// pairs more than two hops apart were legitimate — a brace ending on a tower,
/// panels resting on their rails, a bar and an arm sharing a ball joint. Far
/// apart in the TREE, adjacent in SPACE.
///
/// ⚠ A **fraction**, not a point count. An absolute count is tuned to one
/// assembly's size: 120 points read node contact correctly on a 108 kg trike
/// and misread it on the same vehicle at car scale.
///
/// ⚠⚠ **It was calibrated against a scan that could not see `seat_pan`.** The
/// 6 mm panel meshed to nothing at the 6 mm probe then in use, so "deepest
/// 5.9%" described the probe rather than the vehicle. With a probe that
/// resolves it, the legitimate deep overlaps are declared in
/// [`ALLOWED_OVERLAPS`] instead of being held under a threshold.
const MAX_NODE_OVERLAP: f64 = 0.06;
/// Suspension travel swept for clashes, in degrees — the wishbones are given
/// `+/-0.35 rad`, and this is that range in the units the message prints.
const BUMP_TRAVEL_DEG: f64 = 20.0;
/// Where the sweep was demonstrated FAILING, which is what makes it a gate.
///
/// ★★ **Re-demonstrated after the re-base, and that is the point.** It first
/// failed here on the rideable trike's suspension. The re-base then replaced
/// that suspension outright — ball separation 140 to 280 mm, both pivots
/// raised — so the old witness proved nothing about the new geometry. Re-run
/// at this angle it still fails, `arm_lower_l` entering `arm_upper_l`.
///
/// ⚠ A gate is vacuous until it has been made to fail, and a witness measured
/// on geometry that has since changed is no better than never having one.
const BUMP_FOUL_DEG: f64 = 30.0;

/// Bushing rate used to DRIVE the lower wishbone to a travel angle, and the
/// damping that stops it ringing there. Not a design value: it exists only so
/// the loop can be solved at a chosen pose.
const TRAVEL_DRIVE_STIFFNESS: f64 = 1.0e11;
/// Damping for the same drive. ⚠ Overdamped on purpose — this is a solve, not
/// a simulation of how the suspension behaves.
const TRAVEL_DRIVE_DAMPING: f64 = 2.0e9;
/// Steps to let the driven pose settle.
///
/// Measured: the loop closes to **0.0106 mm at 8 000 steps and 0.0106 mm at
/// 30 000** — the residual is the constraint's own softness, not a transient,
/// so 8 000 buys the same answer for a quarter of the time.
const TRAVEL_SETTLE_STEPS: usize = 8_000;
/// How far the linkage's two held points may sit apart before a settled pose
/// is read. ⛔ Read a pose that has not converged and the sweep tests a
/// vehicle that does not exist.
const MAX_LOOP_RESIDUAL_MM: f64 = 0.05;
/// Steering-against-travel clashes that are KNOWN and accepted, as
/// `(member, travel_deg, lock_deg, why)`.
///
/// ⚠ These are a DESIGN defect, not a modelling one: at full bump the tyre
/// reaches the lower wishbone and at full droop it reaches the upper. Neither
/// single-axis sweep can see them — Oracle 1d steers with the suspension at
/// rest, Oracle 1f moves the suspension with the wheel at rest, and the
/// upright rotates 27-37 deg relative to the arms between those two.
///
/// ⛔ Pinned rather than fixed because the fix is geometry — steering lock,
/// pickup placement, upright offset — and that belongs to the chassis re-size
/// this PR's member screen was built to serve. Pinning keeps the gate live:
/// anything NEW fails, and a pinned clash that stops happening fails too, so
/// the list cannot quietly go stale.
/// ⚠ MuJoCo 4.1+ includes `mj_Jdotv` (`-Jdot·v`, centripetal/Coriolis
/// constraint acceleration bias) in equality reference accelerations (`efc_aref`),
/// which changes the unconstrained front steering yaw at settled full bump
/// (+4.42 deg vs +6.58 deg without `Jdot·v`). At +4.42 deg (and at true
/// straight-ahead 0 deg), full right lock (-34 deg) reaches `arm_lower_l`
/// while full left lock (+34 deg) stays clear.
const ACCEPTED_TRAVEL_CLASHES: &[(&str, f64, f64, &str)] = &[
    (
        "arm_lower_l",
        BUMP_TRAVEL_DEG,
        -STEER_LOCK_DEG,
        "at full bump the tyre reaches the lower wishbone at full right lock",
    ),
    (
        "arm_upper_l",
        -BUMP_TRAVEL_DEG,
        STEER_LOCK_DEG,
        "at full droop the tyre reaches the upper wishbone at full left lock",
    ),
];

/// How far the driven arm may sit from the angle it was asked for.
const TRAVEL_REACHED_TOLERANCE_DEG: f64 = 0.5;
/// Mesh tolerance for the weld-contact probe.
const WELD_PROBE_MM: f64 = 2.0;
/// The g multiple the member screen loads the structure at.
///
/// A kerb strike or a hard landing, which is the case that sizes a chassis
/// member — not the static one, which nothing fails under.
const BUMP_G: f64 = 3.0;
/// Yield of mild steel tube, `MPa`. Nothing is derated: utilisation 1.0 is the
/// edge of the material, and a real design wants a factor on top.
const MILD_STEEL_YIELD_MPA: f64 = 250.0;
/// Yield of 6061-T6, `MPa`. Same caveat.
const AL_6061_YIELD_MPA: f64 = 276.0;
/// Members knowingly past yield, with the utilisation each was accepted at.
///
/// ⛔⛔ **An ACCEPTANCE, not a silence.** The tube stock was sized for the
/// 108 kg rideable trike and never re-based; the screen that says so did not
/// exist until this arc. Re-sizing the chassis is a design decision and it is
/// the next arc, so these four are recorded rather than fixed — but recorded
/// means PINNED, and the gate below fires on a new member going over, on one
/// of these getting worse, and on one of these getting BETTER, because an
/// acceptance nobody revisits is how the list turns back into a mute.
///
/// ⚠ `swingarm` should improve on its own when the wheels are authored: it
/// carries `rim_r`, a 56 kg solid slug standing in for an 18in wheel. The seat
/// members will not — they carry the driver, and his mass is not a placeholder.
///
/// ⛔⛔ **Three of these six are LOWER BOUNDS, not figures.** The screen loads
/// a member with its subtree's weight, which is right for the seat members —
/// the driver genuinely hangs below them — and wrong for anything reacted at
/// the ground. `arm_lower_l`, `arm_lower_r` and `swingarm` carry a CHASSIS
/// load down to a contact patch, not their own wheels' weight, and the screen
/// understates them 2.9x as modelled and 8.3x at the design target. See
/// `cf_assembly_checks::member_load`'s blind spots.
///
/// ⚠ Read `seat_back_rail_left` AND `swingarm` as about half what they say.
/// Wherever two parallel members share one load, the joint tree hands the
/// whole of it to whichever one is the PARENT and the sibling is left holding
/// its own weight alone. Measured off the screen: `seat_back_rail_left`
/// carries 87.2 kg against `seat_back_rail_right`'s 0.46, and `swingarm`
/// 71.2 kg against `swingarm_r`'s 0.92 — two rails carry the driver between
/// them, two arms carry the rear wheel between them.
///
/// ⚠⚠ For `swingarm` that halving runs the OPPOSITE way to the 2.9-8.3x
/// understatement above, so the two corrections partly cancel. It is over
/// yield on any combination of them, which is why the pin stands either way.
///
/// ⚠ These moved 1.5-9% when the section sampler stopped reading `Z` high —
/// the extreme fibre now reaches the outer edge of the outermost sample cell
/// rather than its centre, which makes the screen conservative and every
/// utilisation here slightly larger. Re-pinned to what was measured, because a
/// pin that merely survives its own tolerance band is not a pin.
const ACCEPTED_OVER_YIELD: &[(&str, f64)] = &[
    ("swingarm", 6.785),
    ("seat_back_rail_left", 5.336),
    ("seat_cross", 1.929),
    ("seat_back", 1.472),
    // ⚠ These two crossed when the front wheels gained a FACE — the barrel and
    // the hub had never touched, so each wheel was a floating hoop and a plug
    // until the connectivity check said so. Giving them a disc to span took
    // each wheel from 4.7 kg to 7.6, against 9-11 for a real 17x8 alloy, and
    // the lower wishbones carry that. Nothing is wrong with the wishbones; the
    // model stopped understating what they hold.
    ("arm_lower_r", 1.045),
    ("arm_lower_l", 1.008),
];
/// How much worse an accepted member may get before the gate fires.
///
/// Wide enough that re-meshing or a cell change does not trip it, narrow
/// enough that a real regression does.
const ACCEPTED_DRIFT: f64 = 0.15;

// ── Derivation ──────────────────────────────────────────────────────────

/// Cells [`mass_properties`] evaluates for this box at this spacing.
///
/// The same arithmetic it does internally — it expands the bounds by half a
/// cell each side, then takes `ceil(size / cell)` per axis — so this is the
/// real cost, not an estimate of it.
fn grid_cells(bounds: &Aabb, cell_mm: f64) -> f64 {
    let size = bounds.max - bounds.min;
    ((size.x + cell_mm) / cell_mm).ceil()
        * ((size.y + cell_mm) / cell_mm).ceil()
        * ((size.z + cell_mm) / cell_mm).ceil()
}

/// Smallest box containing both.
fn merged(a: &Aabb, b: &Aabb) -> Aabb {
    Aabb::new(
        Point3::from(a.min.coords.inf(&b.min.coords)),
        Point3::from(a.max.coords.sup(&b.max.coords)),
    )
}

/// One part's mass, both ways, where its centre of mass sits, and what it
/// cost to find out.
struct Derived {
    name: String,
    grid_kg: f64,
    /// The closed form to check against, or `None` for authored geometry —
    /// see [`Derived::relative_error`].
    closed_form_kg: Option<f64>,
    /// The same part integrated on a grid one step finer. Only carried when
    /// there is no closed form, because that refinement is what replaces it.
    refined_kg: Option<f64>,
    world_com_mm: Vector3<f64>,
    /// The part's box, placed in the world frame.
    world_bounds: Aabb,
    cell_mm: f64,
}

impl Derived {
    /// How far the grid integrator sits from the truth, however it is known.
    ///
    /// ★ Two ways, because authored geometry has only one of them. A part
    /// built from **disjoint** primitives has an elementary volume, and the
    /// grid is checked against it. A part with blended fillets, a pocket and a
    /// boss has no such volume — inventing one would be worse than admitting
    /// it — so the grid is checked against **itself, refined**: integrate at
    /// the cell, integrate at half the cell, and require them to agree.
    ///
    /// ⚠ A convergence check is weaker. It catches a grid too coarse for the
    /// feature, which is the failure that actually happens here, but it cannot
    /// catch a solid that is the wrong shape in a way that refines smoothly.
    fn relative_error(&self) -> f64 {
        match (self.closed_form_kg, self.refined_kg) {
            (Some(closed), _) => (self.grid_kg - closed).abs() / closed,
            (None, Some(fine)) => (self.grid_kg - fine).abs() / fine,
            (None, None) => f64::INFINITY,
        }
    }

    /// What the grid was compared against, for the table.
    fn reference_kg(&self) -> Option<f64> {
        self.closed_form_kg.or(self.refined_kg)
    }
}

/// Integrate every part and place its centre of mass in the world frame.
fn derive(
    mechanism: &Mechanism,
    metrics: &HashMap<String, PartMetrics>,
    origins: &HashMap<String, Vector3<f64>>,
) -> Result<Vec<Derived>> {
    let mut out = Vec::new();
    for part in mechanism.parts() {
        let Some(&PartMetrics {
            volume_mm3,
            cell_mm,
        }) = metrics.get(part.name())
        else {
            bail!("no metrics recorded for part {}", part.name());
        };
        let Some(&origin) = origins.get(part.name()) else {
            bail!("no world origin resolved for part {}", part.name());
        };
        let density = part.material().density;
        let Some(props) = mass_properties(part.solid(), density, cell_mm) else {
            bail!("mass_properties found no interior for part {}", part.name());
        };
        let Some(local) = part.solid().bounds() else {
            bail!("part {} has no finite bounds", part.name());
        };
        out.push(Derived {
            name: part.name().to_owned(),
            grid_kg: props.mass,
            closed_form_kg: volume_mm3.map(|v| v * 1e-9 * density),
            refined_kg: match volume_mm3 {
                Some(_) => None,
                // No closed form: integrate again at half the cell. If the
                // coarse pass had missed a feature, halving it would move the
                // answer.
                None => match mass_properties(part.solid(), density, cell_mm / 2.0) {
                    Some(fine) => Some(fine.mass),
                    None => bail!(
                        "part {} vanished at half its cell, so nothing checks its mass",
                        part.name()
                    ),
                },
            },
            world_com_mm: origin + props.center_of_mass.coords,
            world_bounds: Aabb::new(
                Point3::from(local.min.coords + origin),
                Point3::from(local.max.coords + origin),
            ),
            cell_mm,
        });
    }
    Ok(out)
}

// ── Looking at it ───────────────────────────────────────────────────────

/// An articulated pose to export, for looking at what a sweep only counted.
///
/// ⚠⚠ **Only what the corresponding gate actually tests.** These turn the
/// wishbones and leave the wheel where it is, because that IS the comparison
/// the sweep makes — the upright's true pose at travel is set by BOTH
/// wishbones through the linkage, and nothing here solves that. Rendering a
/// guess at it would put a picture on screen that no check stands behind.
///
/// ⛔⛔ **`Bump` MIRRORS the two sides; `Roll` does not, and the difference is
/// not cosmetic.** A rotation about `+x` sends `+y` up and `-y` down, so ONE
/// rotation applied to both wishbones lifts the left and drops the right — a
/// roll pose. The first version of this called that "bump", and the render
/// showed it immediately: left tip at z +324, right at z -24, from a rest of
/// +150 on both.
///
/// ⚠ The SWEEP is unaffected and remains complete: it tests every arm at both
/// extremes, which is the same set of arm positions either way. What was wrong
/// was the name on the picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pose {
    /// As built.
    Rest,
    /// Both wishbones raised by `BUMP_TRAVEL_DEG`, wheel at rest.
    Bump,
    /// Both wishbones lowered by the same, wheel at rest.
    Droop,
    /// One rotation applied to both — left up, right down. What the sweep
    /// itself does.
    Roll,
    /// Uprights, wheels and steer arms at `+STEER_LOCK_DEG` about the kingpin.
    LockLeft,
    /// The same, the other way.
    LockRight,
}

impl Pose {
    fn parse(name: &str) -> Option<Self> {
        match name {
            "rest" => Some(Self::Rest),
            "bump" => Some(Self::Bump),
            "droop" => Some(Self::Droop),
            "roll" => Some(Self::Roll),
            "lock-left" => Some(Self::LockLeft),
            "lock-right" => Some(Self::LockRight),
            _ => None,
        }
    }

    /// Where a part's vertices go in this pose, given the assembly's origins.
    ///
    /// ★ The same pivot and axis the sweeps use: a wishbone turns about its own
    /// body origin on x, and a steered corner turns about its upright's origin
    /// on [`cf_trike::steering_axis`].
    fn place(
        self,
        part: &str,
        origins: &HashMap<String, Vector3<f64>>,
    ) -> Option<(Vector3<f64>, UnitQuaternion<f64>)> {
        const ARMS: [&str; 6] = [
            "arm_lower_l",
            "arm_lower_r",
            "arm_upper_l",
            "arm_upper_l_aft",
            "arm_upper_r",
            "arm_upper_r_aft",
        ];
        let corner = |side: char| -> [String; 4] {
            [
                format!("upright_{side}"),
                format!("rim_f{side}"),
                format!("tyre_f{side}"),
                format!("steer_arm_{side}"),
            ]
        };
        match self {
            Self::Rest => None,
            Self::Bump | Self::Droop | Self::Roll => {
                if !ARMS.contains(&part) {
                    return None;
                }
                let pivot = *origins.get(part)?;
                // ⛔ Mirrored by the side the arm is on, or the pair rolls.
                // `Roll` is the unmirrored case, kept because it is what the
                // sweep applies.
                let hand = if self == Self::Roll || pivot.y >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let deg = hand
                    * if self == Self::Droop {
                        -BUMP_TRAVEL_DEG
                    } else {
                        BUMP_TRAVEL_DEG
                    };
                let axis = nalgebra::Unit::new_normalize(Vector3::x());
                Some((
                    pivot,
                    UnitQuaternion::from_axis_angle(&axis, deg.to_radians()),
                ))
            }
            Self::LockLeft | Self::LockRight => {
                let deg = if self == Self::LockLeft {
                    STEER_LOCK_DEG
                } else {
                    -STEER_LOCK_DEG
                };
                let axis = nalgebra::Unit::new_normalize(cf_trike::steering_axis());
                for side in ['l', 'r'] {
                    if corner(side).iter().any(|n| n == part) {
                        return Some((
                            *origins.get(&format!("upright_{side}"))?,
                            UnitQuaternion::from_axis_angle(&axis, deg.to_radians()),
                        ));
                    }
                }
                None
            }
        }
    }
}

/// Mesh every part and write it to `dir` as an STL, one file per part.
///
/// ⚠ Opt-in via `--out <dir>`. `xtask run-validators` invokes this example
/// with **no arguments**, and a validator that writes files on every CI run
/// would leave litter behind; the asserted zero-argument path stays read-only.
///
/// ⚠ **A part can mesh to nothing.** The tolerance is a *cell size*: the 3 mm
/// seat pan, 3 mm thick at the time, vanished entirely at the 4 mm default
/// that suits a 1.25 m frame and wrote an 84-byte STL containing no triangles
/// — a valid, correctly named, empty file.
///
/// ⚠⚠ **And worse, it can mesh to a THIN version of itself**, which is not
/// empty and so passed. Refinement used to trigger on `faces.is_empty()` —
/// "did it produce anything", not "is it right". Measured at the 4 mm default
/// against each part's closed-form volume: `frame_spine` **8.7%**, `tie_rod`
/// **4.6%**, `frame_diag_l` **11.1%**, all with thousands of faces. These are
/// the files that get manufactured.
///
/// So each part is now refined until its mesh volume is within
/// [`STL_VOLUME_TOLERANCE`] of its closed form, halving down to
/// [`MIN_STL_TOLERANCE_MM`] — and parts with no closed form are reported as
/// unverified rather than assumed right.
///
/// ⚠ **What that costs, measured**: 5.68 M triangles and 558 MB on disk, with
/// the slender parts landing at 1 mm. A wall needs cells finer than the wall;
/// there is no cheaper faithful mesh of a thin tube. Refining
/// *everything* to its mass-integration cell — a different and worse rule —
/// was measured at 8.1 M triangles, since that cell is chosen for integration
/// accuracy rather than for fidelity of the surface.
fn export_stls(
    mechanism: &Mechanism,
    origins: &HashMap<String, Vector3<f64>>,
    metrics: &HashMap<String, PartMetrics>,
    dir: &Path,
    tolerance_mm: f64,
    pose: Pose,
) -> Result<()> {
    // ⚠ Parts go in their own directory, and the merged file stays out of it.
    // `cf-view --assembly` spawns EVERY stl in a directory at its world
    // position, so a merged copy sitting beside the parts draws the whole
    // vehicle twice — once in pieces and once on top of itself.
    let parts_dir = dir.join("parts");
    std::fs::create_dir_all(&parts_dir)
        .with_context(|| format!("creating {}", parts_dir.display()))?;
    let mut assembly = IndexedMesh::default();
    let mut total = 0usize;

    let mut unchecked: Vec<&str> = Vec::new();
    for part in mechanism.parts() {
        // Mesh at what was asked for, and refine until the mesh is the PART.
        //
        // ⚠⚠ This used to refine only what VANISHED — `faces.is_empty()` — and
        // that criterion is "did it produce anything", not "is it right". The
        // tolerance is a cell size, so a slender part does not vanish, it
        // *thins*, and a thinned part has plenty of faces. Measured at the
        // 4 mm default against each part's closed-form volume:
        //
        // | part | exported | true |
        // |---|---|---|
        // | `frame_spine` | **8.7%** | 433 492 mm^3 |
        // | `tie_rod` | **4.6%** | 129 263 mm^3 |
        // | `frame_diag_l` | **11.1%** | 109 005 mm^3 |
        //
        // These are the files that get MANUFACTURED, and nothing objected.
        //
        // ⚠ The closed form is the referent, and not every part has one —
        // authored geometry does not. Those are reported at the end rather
        // than silently treated as correct: a part this cannot read is not a
        // part this has checked.
        let closed_form = metrics.get(part.name()).and_then(|m| m.volume_mm3);
        let faithful = |mesh: &IndexedMesh| match closed_form {
            None => true,
            Some(want) if want <= 0.0 => true,
            Some(want) => ((mesh_volume_mm3(mesh) - want) / want).abs() <= STL_VOLUME_TOLERANCE,
        };
        if closed_form.is_none() {
            unchecked.push(part.name());
        }

        let mut tol = tolerance_mm;
        let mut mesh = part.solid().mesh(tol).geometry;
        while (mesh.faces.is_empty() || !faithful(&mesh)) && tol > MIN_STL_TOLERANCE_MM {
            tol /= 2.0;
            mesh = part.solid().mesh(tol).geometry;
        }
        if mesh.faces.is_empty() {
            bail!(
                "part {} meshed to nothing even at {MIN_STL_TOLERANCE_MM} mm — \
                 its thinnest feature is finer than that",
                part.name()
            );
        }
        if let Some(want) = closed_form.filter(|v| *v > 0.0) {
            let got = mesh_volume_mm3(&mesh);
            let off = (got - want) / want;
            if !off.is_finite() || off.abs() > STL_VOLUME_TOLERANCE {
                bail!(
                    "part {} still meshes to {:.1}% of its closed-form volume at \
                     {MIN_STL_TOLERANCE_MM} mm ({got:.0} vs {want:.0} mm^3) — the \
                     exported solid is not the part",
                    part.name(),
                    100.0 * got / want
                );
            }
        }

        // ⚠ Place it. A part's solid is in its OWN frame; where it sits is in
        // the joint anchors. Writing the mesh as-meshed puts every part on the
        // origin, so opening the folder shows every part in a heap rather
        // than a vehicle.
        let Some(&origin) = origins.get(part.name()) else {
            bail!("no world origin resolved for part {}", part.name());
        };
        // ★ Articulation uses the SAME pivot and rotation the sweeps do, so a
        // picture of a pose is a picture of what the gate compared — not an
        // independent re-derivation that could differ for its own reasons.
        let articulate = pose.place(part.name(), origins);
        for v in &mut mesh.vertices {
            *v += origin;
            if let Some((pivot, rot)) = articulate {
                *v = rot * (*v - pivot) + pivot;
            }
        }

        let base = u32::try_from(assembly.vertices.len())
            .with_context(|| "assembly exceeded u32 vertices")?;
        assembly.vertices.extend(mesh.vertices.iter().copied());
        assembly.faces.extend(
            mesh.faces
                .iter()
                .map(|f| [f[0] + base, f[1] + base, f[2] + base]),
        );

        let path = parts_dir.join(format!("{}.stl", part.name()));
        mesh_io::save_stl(&mesh, &path, true)
            .with_context(|| format!("writing {}", path.display()))?;
        let refined = if tol < tolerance_mm { " (refined)" } else { "" };
        println!(
            "  {:<12} {:>8} triangles at {:>5} mm{refined}",
            part.name(),
            mesh.faces.len(),
            tol,
        );
        total += mesh.faces.len();
    }

    // ⚠ Say what could not be checked. A part with no closed form was meshed
    // and written like any other, but nothing verified the mesh IS the part —
    // and a silent pass reads identically to a verified one.
    if unchecked.is_empty() {
        println!(
            "  every part's mesh within {:.0}% of its closed-form volume",
            STL_VOLUME_TOLERANCE * 100.0
        );
    } else {
        println!(
            "  {} of {} parts have no closed form and their meshes are UNVERIFIED: {}",
            unchecked.len(),
            mechanism.parts().len(),
            unchecked.join(", ")
        );
    }

    // One file with the whole thing in it, so "look at the trike" is a
    // single open rather than one per part.
    let whole = dir.join("trike_assembled.stl");
    mesh_io::save_stl(&assembly, &whole, true)
        .with_context(|| format!("writing {}", whole.display()))?;

    let (lo, hi) = bounds_of(&assembly)?;
    println!(
        "  {total} triangles -> {}\n  assembled: {} spans x {:.0}..{:.0}  y {:.0}..{:.0}  z {:.0}..{:.0} mm",
        dir.display(),
        whole.file_name().unwrap_or_default().to_string_lossy(),
        lo.x,
        hi.x,
        lo.y,
        hi.y,
        lo.z,
        hi.z
    );
    println!(
        "  assembled, part by part, with a visibility toggle each:\n    \
         cargo run --release -p cf-viewer --bin cf-view -- --assembly {}",
        parts_dir.display()
    );

    // The assembly must actually span the vehicle. If placement silently
    // regressed, every part would sit on the origin and this would collapse.
    let span_x = hi.x - lo.x;
    if !span_x.is_finite() || span_x < WHEELBASE_MM * 0.9 {
        bail!(
            "the assembled mesh spans only {span_x:.0} mm in x, but the wheelbase \
             is {WHEELBASE_MM} mm — the parts are not placed"
        );
    }
    Ok(())
}

/// World position of a body at the reference configuration: `body_pos` is
/// relative to the parent, so composing the chain is a sum.
fn body_world(model: &MjModel, mut body: usize) -> Vector3<f64> {
    let mut at = Vector3::zeros();
    for _ in 0..dim(model.nbody) {
        if body == 0 {
            break;
        }
        at += body_pos(model, body);
        body = usize::try_from(model.body_parentid[body]).unwrap_or(0);
    }
    at
}

/// Axis-aligned extent of a mesh.
fn bounds_of(mesh: &IndexedMesh) -> Result<(Vector3<f64>, Vector3<f64>)> {
    let Some(first) = mesh.vertices.first() else {
        bail!("cannot bound an empty mesh");
    };
    let mut lo = first.coords;
    let mut hi = first.coords;
    for v in &mesh.vertices {
        if !v.coords.iter().all(|c| c.is_finite()) {
            bail!("mesh contains non-finite vertex: {v:?}");
        }
        lo = lo.inf(&v.coords);
        hi = hi.sup(&v.coords);
    }
    Ok((lo, hi))
}

// ── Entry point ─────────────────────────────────────────────────────────

fn main() -> Result<()> {
    // ⚠ Arguments are optional and the zero-argument path is the asserted one.
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let out_dir = flag("--out").map(PathBuf::from);
    let pose = match flag("--pose") {
        None => Pose::Rest,
        Some(name) => Pose::parse(&name).ok_or_else(|| {
            anyhow::anyhow!(
                "--pose takes rest, bump, droop, roll, lock-left or lock-right, got {name}"
            )
        })?,
    };
    let tolerance_mm = match flag("--tolerance") {
        Some(t) => t
            .parse::<f64>()
            .with_context(|| format!("--tolerance {t} is not a number"))?,
        None => STL_TOLERANCE_MM,
    };
    if !(tolerance_mm > 0.0 && tolerance_mm.is_finite()) {
        bail!("--tolerance must be positive and finite, got {tolerance_mm}");
    }

    let Trike {
        mechanism,
        metrics,
        origins,
    } = cf_trike::trike()?;
    let derived = derive(&mechanism, &metrics, &origins)?;

    if derived.len() != EXPECTED_PARTS {
        bail!(
            "derived {} parts, expected {EXPECTED_PARTS} — every oracle below \
             walks this collection, and a short walk passes quietly",
            derived.len()
        );
    }

    // ── Oracle 0: the articulation is what it is meant to be ────────
    //
    // Welds are free: `JointKind::Fixed` emits no joint and no coordinate, so
    // the welds here cost the solver nothing. They were 1e-9 rad revolutes
    // before cf-design grew a weld, and those were six real degrees of
    // freedom pretending to be none.
    // ⚠ Read from the harness rather than recomputed here. These five
    // expressions existed inline AND in `cf_assembly_checks::counts` — the
    // crate was extracted and this caller was never switched over, which left
    // a public function with no users and its only user duplicating it.
    let tally = cf_assembly_checks::counts(&mechanism);
    println!(
        "reverse trike — {} parts, {} welds, {} dof in the tree, {} \
         linkage holding {} of them: {} left",
        tally.parts,
        tally.welds,
        tally.tree_dof,
        tally.linkages,
        tally.held_dof,
        tally.free_dof()
    );
    if tally.linkages != EXPECTED_LINKAGES {
        bail!("{} linkages, expected {EXPECTED_LINKAGES}", tally.linkages);
    }
    if tally.welds != EXPECTED_WELDS {
        bail!("{} welds, expected {EXPECTED_WELDS}", tally.welds);
    }
    if tally.tree_dof != EXPECTED_DOF {
        bail!(
            "{} degrees of freedom, expected {EXPECTED_DOF}",
            tally.tree_dof
        );
    }
    println!();
    println!(
        "{:<12} {:>10} {:>12} {:>9}   {:>8} {:>8} {:>8} {:>7} {:>9}",
        "part", "grid kg", "checked vs", "rel err", "com x", "com y", "com z", "cell", "cells"
    );
    for d in &derived {
        println!(
            "{:<12} {:>10.4} {:>12.4} {:>8.3}% {:>9.1} {:>8.1} {:>8.1} {:>7.1} {:>8.2}M",
            d.name,
            d.grid_kg,
            d.reference_kg().unwrap_or(f64::NAN),
            d.relative_error() * 100.0,
            d.world_com_mm.x,
            d.world_com_mm.y,
            d.world_com_mm.z,
            d.cell_mm,
            grid_cells(&d.world_bounds, d.cell_mm) / 1e6,
        );
    }

    // ── Oracle 1: the integrator against closed form ────────────────
    for d in &derived {
        if !d.relative_error().is_finite() {
            bail!(
                "part {} produced non-finite mass relative error: {}",
                d.name,
                d.relative_error()
            );
        }
    }
    let worst = derived
        .iter()
        .max_by(|a, b| a.relative_error().total_cmp(&b.relative_error()));
    if let Some(w) = worst {
        println!(
            "\nworst grid error (closed form, or the grid refined): {:.3}% on {} (tolerance {:.1}%)",
            w.relative_error() * 100.0,
            w.name,
            MASS_TOLERANCE * 100.0
        );
        if !w.relative_error().is_finite() || w.relative_error() > MASS_TOLERANCE {
            bail!(
                "part {} integrated to {:.4} kg against a reference of {:.4} kg — \
                 {:.3}% apart, over the {:.1}% tolerance",
                w.name,
                w.grid_kg,
                w.reference_kg().unwrap_or(f64::NAN),
                w.relative_error() * 100.0,
                MASS_TOLERANCE * 100.0
            );
        }
    }

    // ── What the missing weld joint costs, measured ─────────────────
    //
    // `mass_properties` evaluates a uniform grid over the solid's bounding
    // box, so cost follows the box and the thinnest feature, not the amount
    // of material. Translation does not grow a box (`bounds.rs:185` shifts
    // min and max by the offset), so WHERE a part sits is free. What is not
    // free is how many parts it is: the spine and the cross-member are one
    // weldment, and integrating them as one part means gridding the empty
    // box that spans both.
    let weld_members: Vec<&Derived> = derived
        .iter()
        .filter(|d| d.name.starts_with("frame_"))
        .collect();
    if weld_members.len() != WELDED_FRAME_MEMBERS {
        bail!(
            "found {} welded frame members, expected {WELDED_FRAME_MEMBERS}",
            weld_members.len()
        );
    }
    if let Some((first, rest)) = weld_members.split_first() {
        let as_members: f64 = weld_members
            .iter()
            .map(|d| grid_cells(&d.world_bounds, d.cell_mm))
            .sum();
        let box_of_all = rest
            .iter()
            .fold(first.world_bounds, |acc, d| merged(&acc, &d.world_bounds));
        let as_one = grid_cells(&box_of_all, first.cell_mm);
        println!(
            "\nframe weldment at a {:.1} mm cell: {:.1}M cells as {} members, \
             {:.1}M as one part ({:.1}x)",
            first.cell_mm,
            as_members / 1e6,
            weld_members.len(),
            as_one / 1e6,
            as_one / as_members,
        );
    }

    // ── Oracle 1b: every weld joins metal that touches ──────────────
    //
    // Nothing else here can see this. The mass gate checks each part alone,
    // the anchor gates check three dimensions, and a part welded in the joint
    // graph can float in space with all of them green. It did: the seat and
    // the rider hung 31 mm clear of the frame, and the swingarm straddled the
    // spine without reaching it — ten disconnected welds in all.
    //
    // ⚠ Welds only. A revolute is a bearing, and a wheel on an axle does not
    // touch the arm that carries it, so requiring contact there would be
    // asking the model to draw an axle it has no reason to draw.
    {
        let by_name: HashMap<&str, &Part> =
            mechanism.parts().iter().map(|p| (p.name(), p)).collect();
        let mut worst: Option<(String, f64)> = None;
        for joint in mechanism.joints().iter().filter(|j| j.kind().is_weld()) {
            let (Some(child), Some(parent)) =
                (by_name.get(joint.child()), by_name.get(joint.parent()))
            else {
                continue;
            };
            let (Some(&co), Some(&po)) = (origins.get(joint.child()), origins.get(joint.parent()))
            else {
                bail!(
                    "no world origin for {} or {}",
                    joint.child(),
                    joint.parent()
                );
            };
            // ⚠ The probe tolerance is load-bearing. At 6 mm a 6 mm panel
            // meshes to nothing and reads as an infinite gap, and a round tube
            // sitting on a round tube reads several millimetres apart because
            // no vertex lands on the tangent point.
            let probe = child.solid().mesh(WELD_PROBE_MM).geometry;
            if probe.vertices.is_empty() {
                bail!(
                    "part {} meshed to nothing at the {WELD_PROBE_MM} mm probe \
                     tolerance, so its contact cannot be checked",
                    joint.child()
                );
            }
            let clearance = probe
                .vertices
                .iter()
                .map(|v| parent.solid().evaluate(&Point3::from(v.coords + co - po)))
                .fold(f64::INFINITY, min_or_nan);
            if !clearance.is_finite() {
                bail!(
                    "weld {} -> {} produced non-finite clearance: {clearance}",
                    joint.parent(),
                    joint.child()
                );
            }
            if worst.as_ref().is_none_or(|(_, w)| clearance > *w) {
                worst = Some((
                    format!("{} -> {}", joint.parent(), joint.child()),
                    clearance,
                ));
            }
        }
        match worst {
            None => bail!("no welds found to check — the assembly lost its welds"),
            Some((where_, clearance)) => {
                println!(
                    "loosest weld: {where_} at {clearance:+.2} mm (negative is metal in metal)"
                );
                if !clearance.is_finite() || clearance > 0.0 {
                    bail!(
                        "weld {where_} joins parts {clearance:.2} mm apart — welded in \
                         the joint graph, floating in space"
                    );
                }
            }
        }
    }

    // ── Oracle 1c: the rear wheel does not live inside the frame ────
    //
    // Measured off the built parts rather than off the constants, so it still
    // means something if either moves. ⚠ Deliberately arithmetic on world
    // bounding boxes: `Solid::evaluate` on a CSG solid returns a bound, not a
    // distance — it reported this very clash as 0.8 mm deep when it is 40 —
    // so its sign can be trusted and its magnitude cannot.
    {
        let bound = |name: &str| -> Result<Aabb> {
            let d = derived
                .iter()
                .find(|d| d.name == name)
                .ok_or_else(|| anyhow::anyhow!("no part {name}"))?;
            Ok(d.world_bounds)
        };
        let spine_tail = bound("frame_spine")?.max.x;
        let tyre_front = bound("tyre_r")?.min.x;
        let clearance = tyre_front - spine_tail;
        println!(
            "rear wheel to spine tail: {clearance:+.1} mm (spine ends {spine_tail:.0}, \
             tyre starts {tyre_front:.0})"
        );
        if !clearance.is_finite() || clearance <= 0.0 {
            bail!(
                "the rear tyre reaches x={tyre_front:.0} and the spine runs to \
                 x={spine_tail:.0} — the wheel is {:.0} mm inside the frame",
                -clearance
            );
        }
    }

    // ── Oracle 1d: the steering turns without hitting the frame ─────
    //
    // Every other check here is at the reference pose. A vehicle that is fine
    // at rest and jams at full lock is still broken, and nothing above would
    // notice: the masses are right, the welds touch, the contact patches are
    // where they belong.
    //
    // ⚠ Sign only. `Solid::evaluate` on a CSG solid is a bound — it read a
    // 40 mm interpenetration as 0.8 — so this asks whether any point of the
    // turned wheel is INSIDE a frame member, never how far from it.
    {
        let by_name: HashMap<&str, &Part> =
            mechanism.parts().iter().map(|p| (p.name(), p)).collect();
        let kingpin_axis = nalgebra::Unit::new_normalize(cf_trike::steering_axis());
        let pivot = *origins
            .get("upright_l")
            .ok_or_else(|| anyhow::anyhow!("no upright to steer about"))?;
        let tyre = by_name
            .get("tyre_fl")
            .ok_or_else(|| anyhow::anyhow!("no front tyre"))?;
        let tyre_origin = *origins
            .get("tyre_fl")
            .ok_or_else(|| anyhow::anyhow!("no front tyre origin"))?;
        let probe = tyre.solid().mesh(STEER_PROBE_MM).geometry;
        if probe.vertices.is_empty() {
            bail!("the front tyre meshed to nothing at {STEER_PROBE_MM} mm");
        }
        // ⛔⛔ **The member list was two parts the tyre cannot reach.** It read
        // `frame_cross` and `frame_diag_l` only, and the arithmetic forbids a
        // clash with either at ANY angle: the kingpin sits at y = 815, the
        // tyre's 310 mm radius sweeps inboard no further than y = 505, and the
        // outermost thing those members touch is the 380 mm pickup line. That
        // is 125 mm no steering angle can close — so the sweep was silent at
        // full lock and silent at 180 degrees alike, and silence was the only
        // answer it could give.
        //
        // What the steered wheel CAN reach is what runs out into its swept
        // zone: the wishbones and the tower, which span from the pickups out
        // to the upright the tyre is mounted on.
        //
        // ⚠⚠ Only parts that HOLD STILL under steering, which is a shorter list
        // than it looks. `rim_fl`, `tyre_fl` and `steer_arm_l` ride on the
        // upright. And the TIE ROD is pulled along by the steer arms — adding
        // it here reported the tyre entering it at -34 deg, which is an
        // artefact of comparing a turned wheel against an unturned rod, not a
        // clash. The wishbones and towers are the genuine article: the upright
        // rotates about the kingpin relative to them, so their resting pose IS
        // where they are at lock.
        for lock_deg in [STEER_LOCK_DEG, -STEER_LOCK_DEG] {
            let rot = UnitQuaternion::from_axis_angle(&kingpin_axis, lock_deg.to_radians());
            for member in [
                "frame_cross",
                "frame_diag_l",
                "tower_l",
                "arm_lower_l",
                "arm_upper_l",
                "arm_upper_l_aft",
            ] {
                let fixed = by_name
                    .get(member)
                    .ok_or_else(|| anyhow::anyhow!("no member {member}"))?;
                let fixed_origin = *origins
                    .get(member)
                    .ok_or_else(|| anyhow::anyhow!("no origin for {member}"))?;
                let mut inside = false;
                for v in &probe.vertices {
                    let world = pivot + rot * (v.coords + tyre_origin - pivot);
                    let sd = fixed.solid().evaluate(&Point3::from(world - fixed_origin));
                    if !sd.is_finite() {
                        bail!(
                            "at {lock_deg:+.0} deg of lock SDF evaluation against {member} was non-finite: {sd}"
                        );
                    }
                    if sd < 0.0 {
                        inside = true;
                        break;
                    }
                }
                if inside {
                    bail!("at {lock_deg:+.0} deg of lock the front tyre enters {member}");
                }
            }
        }
        println!(
            "steering sweeps +/-{STEER_LOCK_DEG:.0} deg clear of the frame, towers \
             and wishbones"
        );
    }

    // ── Oracle 1g: nothing occupies the same space as anything else ─
    //
    // ★ The check that catches a part which is the right SHAPE, the right MASS
    // and in the WRONG PLACE — which no mass or volume gate can see, because
    // each of them reads one part at a time in its own frame. It found the
    // frame still braced 292 mm past the suspension pickups, through the
    // volume the lower wishbone swings in, after three other gates passed.
    //
    // ⚠ Lives in `cf-assembly-checks` and knows nothing about vehicles.
    {
        let found = cf_assembly_checks::overlapping_pairs(&mechanism, &origins, PAIR_PROBE_MM);
        // ⛔⛔ Ask what the scan could NOT read before reading what it found. A
        // part that meshes to no probe points contributes nothing to every
        // pair it is in, so it cannot be reported as overlapping anything and
        // its silence is indistinguishable from innocence.
        if !found.unreadable.is_empty() {
            bail!(
                "the interpenetration scan could not read {} part(s) at a \
                 {PAIR_PROBE_MM} mm probe, so they were invisible to every \
                 comparison it made: {}",
                found.unreadable.len(),
                found.unreadable.join(", ")
            );
        }
        // ⚠ Judged by the same [`pin_verdict`] the over-yield acceptances
        // use. The two lists were written out longhand side by side and had
        // already drifted apart on what counts as stale; one rule, worded
        // twice, is the shape that lets that happen.
        let allowance = |a: &str, b: &str| {
            ALLOWED_OVERLAPS
                .iter()
                .find(|(x, y, _, _)| (*x == a && *y == b) || (*x == b && *y == a))
                .map(|(_, _, was, _)| *was)
        };
        let mut objections: Vec<String> = Vec::new();
        for o in &found.pairs {
            let pct = o.fraction * 100.0;
            match pin_verdict(
                o.fraction,
                allowance(&o.a, &o.b),
                MAX_NODE_OVERLAP,
                ALLOWED_OVERLAP_DRIFT,
            ) {
                Some(Pin::Unaccepted) => objections.push(format!(
                    "{} <-> {}: {pct:.1}% of one is inside the other ({} points), \
                     and nothing declares that legitimate",
                    o.a, o.b, o.points
                )),
                Some(Pin::Worse(was)) => objections.push(format!(
                    "{} <-> {} was allowed at {:.1}% and is now {pct:.1}%",
                    o.a,
                    o.b,
                    was * 100.0
                )),
                Some(Pin::Better(was)) => objections.push(format!(
                    "{} <-> {} was allowed at {:.1}% and is now {pct:.1}% — re-pin it",
                    o.a,
                    o.b,
                    was * 100.0
                )),
                Some(Pin::Clear(was)) => objections.push(format!(
                    "{} <-> {} is allowed at {:.1}% and now reads {pct:.1}%, clear of \
                     the {:.1}% line — take it out of the allowance list",
                    o.a,
                    o.b,
                    was * 100.0,
                    MAX_NODE_OVERLAP * 100.0
                )),
                Some(Pin::NonFinite) => objections.push(format!(
                    "{} <-> {} produced non-finite overlap fraction: {}",
                    o.a, o.b, o.fraction
                )),
                None => {}
            }
        }
        // The one rule with no analogue on the yield side: a declared pair the
        // scan stopped reporting altogether, which reads as compliance.
        for (a, b, _, _) in ALLOWED_OVERLAPS {
            if !found
                .pairs
                .iter()
                .any(|o| (o.a == *a && o.b == *b) || (o.a == *b && o.b == *a))
            {
                objections.push(format!(
                    "{a} <-> {b} is declared but the scan no longer reports the pair \
                     at all — take it out of the allowance list"
                ));
            }
        }
        if !objections.is_empty() {
            bail!(
                "the interpenetration scan moved:\n  {}",
                objections.join("\n  ")
            );
        }
        println!(
            "  {} declared overlap(s) allowed and pinned",
            ALLOWED_OVERLAPS.len()
        );
    }

    // ── Oracle 1h: every part is ONE body ───────────────────────────
    //
    // ★★★ Nothing above can see this. Mass integrates perfectly well over two
    // lumps, a convergence check against a finer grid agrees with itself,
    // interpenetration is about pairs rather than insides, and the member
    // screen reads a load. Every one of those questions has a sensible answer
    // for an object in two pieces.
    //
    // ⚠ Each part at its OWN cell — the one it is already integrated at. No
    // single figure works: a 2300 mm rail needs a coarse cell to fit in memory
    // and a 2 mm tube wall needs a fine one to survive the fill.
    {
        let cells: cf_assembly_checks::connectivity::Cells = metrics
            .iter()
            .map(|(name, m)| (name.clone(), m.cell_mm))
            .collect();
        let bodies = cf_assembly_checks::connectivity::disconnected_parts(&mechanism, &cells);
        println!(
            "{} of {} parts examined for connectivity{}",
            bodies.examined,
            bodies.examined + bodies.unreadable.len(),
            if bodies.unreadable.is_empty() {
                String::new()
            } else {
                // ⚠ NAMED, not counted. "5 unread" tells a reader nothing
                // about which five, and a population that shrank silently is
                // the defect this crate has now had three times.
                format!(
                    " — unread at their own cell: {}",
                    bodies.unreadable.join(", ")
                )
            }
        );
        for s in &bodies.split {
            println!(
                "    {:<22} {} bodies, largest holds {:.1}%",
                s.part,
                s.components,
                s.largest_share * 100.0
            );
        }
        if !bodies.split.is_empty() {
            bail!(
                "{} part(s) are more than one body: {}",
                bodies.split.len(),
                bodies
                    .split
                    .iter()
                    .map(|s| format!("{} ({})", s.part, s.components))
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
    }

    // ── Oracle 1f: the suspension moves without hitting anything ────
    //
    // The steering sweep above moves the wheel. Nothing moved the suspension,
    // which is the one motion the wishbones exist to have — so ten parts and
    // a degree of freedom per front wheel went in with no clash check at all.
    //
    // ★ A wishbone's travel is an **exact** rotation about its own pivot axis,
    // which is the x axis through its body origin. That is what makes this a
    // measurement rather than an approximation: no constraint solving is
    // needed to know where the arm goes.
    //
    // ⚠ Sign only, for the reason the steering sweep gives: `Solid::evaluate`
    // on a CSG solid is a bound, not a distance.
    //
    // ⚠ A part is never swept against what it is JOINED to. The arms pivot on
    // those, so they touch by construction, and a scan that included them
    // would report the joint as a collision and be switched off.
    {
        let by_name: HashMap<&str, &Part> =
            mechanism.parts().iter().map(|p| (p.name(), p)).collect();
        let axis = nalgebra::Unit::new_normalize(Vector3::x());
        let mut swept = 0_usize;

        // Joined pairs, read off the assembly rather than listed here. A
        // hardcoded list of exceptions is a list that rots: this one would
        // have had to grow every time a part was added, and the first thing
        // the scan reported was a wishbone "entering" the upright hanging
        // off its own ball joint.
        //
        // ⚠ Inert as the list below stands — removing this changes nothing,
        // because the parts it would excuse are already out of that list for
        // travelling with the arm. It is here so that adding a part to the
        // list cannot resurrect the false positive that produced it.
        let mut joined: HashSet<(&str, &str)> = HashSet::new();
        for j in mechanism.joints() {
            joined.insert((j.parent(), j.child()));
            joined.insert((j.child(), j.parent()));
        }
        for l in mechanism.linkages() {
            joined.insert((l.a(), l.b()));
            joined.insert((l.b(), l.a()));
        }

        for arm in [
            "arm_lower_l",
            "arm_lower_r",
            "arm_upper_l",
            "arm_upper_l_aft",
            "arm_upper_r",
            "arm_upper_r_aft",
        ] {
            let part = by_name
                .get(arm)
                .ok_or_else(|| anyhow::anyhow!("no part {arm}"))?;
            let origin = *origins
                .get(arm)
                .ok_or_else(|| anyhow::anyhow!("no origin for {arm}"))?;
            // The pivot is the arm's own body origin — the midpoint of its two
            // frame pickups, which is a point on its axis.
            let pivot = origin;
            let probe = part.solid().mesh(STEER_PROBE_MM).geometry;
            if probe.vertices.is_empty() {
                bail!("{arm} meshed to nothing at {STEER_PROBE_MM} mm");
            }

            for deg in [BUMP_TRAVEL_DEG, -BUMP_TRAVEL_DEG] {
                let rot = UnitQuaternion::from_axis_angle(&axis, deg.to_radians());
                // ⚠ Only parts that do NOT travel with this arm. The
                // upright, its wheel, the steer arm and the bar all ride on
                // the wishbone, so sweeping the arm against their resting
                // pose would compare a part with where its own passengers
                // used to be. What is left is genuinely independent: the
                // frame, the towers, the seat, and the other wishbones.
                for other in [
                    "frame_spine",
                    "frame_cross",
                    "frame_diag_l",
                    "frame_diag_r",
                    "tower_l",
                    "tower_r",
                    "seat_cross",
                    "arm_lower_l",
                    "arm_lower_r",
                    "arm_upper_l",
                    "arm_upper_l_aft",
                    "arm_upper_r",
                    "arm_upper_r_aft",
                ] {
                    if other == arm || joined.contains(&(arm, other)) {
                        continue;
                    }
                    let fixed = by_name
                        .get(other)
                        .ok_or_else(|| anyhow::anyhow!("no part {other}"))?;
                    let fixed_origin = *origins
                        .get(other)
                        .ok_or_else(|| anyhow::anyhow!("no origin for {other}"))?;
                    let mut inside = false;
                    for v in &probe.vertices {
                        let world = pivot + rot * (v.coords + origin - pivot);
                        let sd = fixed.solid().evaluate(&Point3::from(world - fixed_origin));
                        if !sd.is_finite() {
                            bail!(
                                "at {deg:+.0} deg of travel SDF evaluation of {arm} against {other} was non-finite: {sd}"
                            );
                        }
                        if sd < 0.0 {
                            inside = true;
                            break;
                        }
                    }
                    if inside {
                        bail!(
                            "at {deg:+.0} deg of travel {arm} enters {other} — the \
                             suspension cannot move through its declared range"
                        );
                    }
                    swept += 1;
                }
            }
        }
        if swept == 0 {
            bail!("the bump sweep compared nothing, so it proves nothing");
        }
        println!(
            "suspension sweeps +/-{BUMP_TRAVEL_DEG:.0} deg clear \
             ({swept} arm-against-part checks; the wishbones foul each other \
             at {BUMP_FOUL_DEG:.0} deg)"
        );
    }

    // ── Oracle 1h: it steers AT TRAVEL, not only at rest ────────────
    //
    // Oracle 1d steers the wheel with the suspension at rest. Oracle 1f moves
    // the suspension with the wheel at rest. Interference lives in the PRODUCT
    // of those, and neither sweep enters it.
    //
    // ⚠ That gap is not small. Measured here: driving the lower wishbone to
    // +20 deg pulls the upper to **+23.0 deg**, and the upright ends up
    // **27.1 deg** rotated relative to `arm_upper_l` (36.8 deg at droop). The
    // wishbone sweeps roughly a quarter-turn past the wheel it carries, so
    // where the tyre may go at rest says nothing about where it may go at
    // travel.
    //
    // ⛔⛔ **The two arms do NOT travel by the same angle.** That difference
    // IS the camber change. Forcing both to one angle is not a pose the
    // linkage has: measured, it leaves the ball joints **45.7 mm** apart.
    // `Pose::Bump` turns both together and is honest about being a picture of
    // what Oracle 1f compares, not of a pose the vehicle can hold.
    //
    // ★ So the pose is SOLVED, not assumed: the lower arm is driven by its own
    // bushing and the loop is left to close, which is the one thing here that
    // needs the physics rather than the geometry. The residual is asserted
    // before any pose is read — an unconverged solve would otherwise hand this
    // sweep a vehicle that does not exist.
    {
        let by_name: HashMap<&str, &Part> =
            mechanism.parts().iter().map(|p| (p.name(), p)).collect();
        let mut model = mechanism
            .to_model(SIM_RESOLUTION_MM, SIM_RESOLUTION_MM)
            .map_err(|e| anyhow::anyhow!("to_model failed: {e:?}"))?;
        model.opt.disableflags |= DisableFlags::CONTACT.bits().cast_signed();
        model.opt.gravity = [0.0; 3];
        let body_of = |m: &MjModel, name: &str| -> Result<usize> {
            body_id(m, name).ok_or_else(|| anyhow::anyhow!("no body {name}"))
        };
        let joint_of = |m: &MjModel, name: &str| -> Result<usize> {
            joint_id(m, name).ok_or_else(|| anyhow::anyhow!("no joint {name}"))
        };

        // Rest poses, for the body-frame offset of each solid.
        let mut rest = mujoco::make_data(&model);
        forward_checked(&model, &mut rest).map_err(|e| anyhow::anyhow!("forward failed: {e:?}"))?;
        let rest_pos: Vec<Vector3<f64>> =
            (0..dim(model.nbody)).map(|b| body_xpos(&rest, b)).collect();

        let settle =
            |deg: f64| -> Result<(Vec<Vector3<f64>>, Vec<nalgebra::Matrix3<f64>>, f64, f64)> {
                let mut m = model.clone();
                for name in ["arm_lower_l_joint", "arm_lower_r_joint"] {
                    let j = joint_of(&m, name)?;
                    let q0 = usize::try_from(m.jnt_qposadr[j])
                        .map_err(|_| anyhow::anyhow!("invalid jnt_qposadr for {name}"))?;
                    let d0 = usize::try_from(m.jnt_dofadr[j])
                        .map_err(|_| anyhow::anyhow!("invalid jnt_dofadr for {name}"))?;
                    m.qpos_spring[q0] = deg.to_radians();
                    m.jnt_stiffness[j] = TRAVEL_DRIVE_STIFFNESS;
                    m.dof_damping[d0] = TRAVEL_DRIVE_DAMPING;
                }
                let mut d = mujoco::make_data(&m);
                forward_checked(&m, &mut d)
                    .map_err(|e| anyhow::anyhow!("forward failed: {e:?}"))?;
                for step in 0..TRAVEL_SETTLE_STEPS {
                    step_checked(&m, &mut d)
                        .map_err(|e| anyhow::anyhow!("settle step {step} failed: {e:?}"))?;
                }
                let mut loop_gap: f64 = 0.0;
                for e in 0..dim(m.neq) {
                    let a = usize::try_from(m.eq_obj1id[e])
                        .map_err(|_| anyhow::anyhow!("invalid eq_obj1id for equality {e}"))?;
                    let b = usize::try_from(m.eq_obj2id[e])
                        .map_err(|_| anyhow::anyhow!("invalid eq_obj2id for equality {e}"))?;
                    let dd = &m.eq_data[e * MJ_NEQDATA..e * MJ_NEQDATA + 6];
                    let pa =
                        body_xpos(&d, a) + body_xmat(&d, a) * Vector3::new(dd[0], dd[1], dd[2]);
                    let pb =
                        body_xpos(&d, b) + body_xmat(&d, b) * Vector3::new(dd[3], dd[4], dd[5]);
                    loop_gap = max_or_nan(loop_gap, (pa - pb).norm());
                }
                let lower_l_q = usize::try_from(m.jnt_qposadr[joint_of(&m, "arm_lower_l_joint")?])
                    .map_err(|_| anyhow::anyhow!("invalid jnt_qposadr for arm_lower_l_joint"))?;
                let reached = d.qpos[lower_l_q].to_degrees();
                if !reached.is_finite() || (reached - deg).abs() > TRAVEL_REACHED_TOLERANCE_DEG {
                    bail!(
                        "the lower wishbone was driven to {deg:+.0} deg and reached \
                     {reached:+.2} — the pose this sweep tests is not the pose \
                     it asked for"
                    );
                }
                if !loop_gap.is_finite() || loop_gap > MAX_LOOP_RESIDUAL_MM {
                    bail!(
                        "the linkage did not close at {deg:+.0} deg of travel \
                     ({loop_gap:.3} mm apart) — no pose to sweep"
                    );
                }
                let nbody = dim(m.nbody);
                let xpos: Vec<Vector3<f64>> = (0..nbody).map(|b| body_xpos(&d, b)).collect();
                let xmat: Vec<nalgebra::Matrix3<f64>> =
                    (0..nbody).map(|b| body_xmat(&d, b)).collect();
                Ok((xpos, xmat, reached, loop_gap))
            };

        let tyre = by_name
            .get("tyre_fl")
            .ok_or_else(|| anyhow::anyhow!("no front tyre"))?;
        let probe = tyre.solid().mesh(STEER_PROBE_MM).geometry;
        if probe.vertices.is_empty() {
            bail!("the front tyre meshed to nothing at {STEER_PROBE_MM} mm");
        }
        let tyre_b = body_of(&model, "tyre_fl")?;
        let upright_b = body_of(&model, "upright_l")?;
        let tyre_origin = *origins
            .get("tyre_fl")
            .ok_or_else(|| anyhow::anyhow!("no tyre origin"))?;
        let upright_origin = *origins
            .get("upright_l")
            .ok_or_else(|| anyhow::anyhow!("no upright origin"))?;

        let mut checks = 0_usize;
        let mut accepted = 0_usize;
        let mut worst_residual: f64 = 0.0;
        for travel in [0.0, BUMP_TRAVEL_DEG, -BUMP_TRAVEL_DEG] {
            let (pos, mat, reached, residual) = settle(travel)?;
            worst_residual = worst_residual.max(residual);
            // A solid sits at `origin` in world at rest, and the body frame is
            // at `rest_pos`; that offset is constant in the body frame, so the
            // solid's world placement at any pose is pos + mat * offset.
            let place = |b: usize, origin: Vector3<f64>, local: Vector3<f64>| -> Vector3<f64> {
                pos[b] + mat[b] * (local + origin - rest_pos[b])
            };
            let unplace = |b: usize, origin: Vector3<f64>, world: Vector3<f64>| -> Vector3<f64> {
                mat[b].transpose() * (world - pos[b]) - (origin - rest_pos[b])
            };
            // The kingpin travels with the upright, so both its point and its
            // direction come from the settled pose rather than from rest.
            let kingpin_point = place(upright_b, upright_origin, Vector3::zeros());
            let kingpin_axis =
                nalgebra::Unit::new_normalize(mat[upright_b] * cf_trike::steering_axis());

            for lock_deg in [STEER_LOCK_DEG, -STEER_LOCK_DEG] {
                let steer = UnitQuaternion::from_axis_angle(&kingpin_axis, lock_deg.to_radians());
                for member in ["arm_lower_l", "arm_upper_l", "arm_upper_l_aft", "tower_l"] {
                    let fixed = by_name
                        .get(member)
                        .ok_or_else(|| anyhow::anyhow!("no member {member}"))?;
                    let fixed_b = body_of(&model, member)?;
                    let fixed_origin = *origins
                        .get(member)
                        .ok_or_else(|| anyhow::anyhow!("no origin for {member}"))?;
                    let mut inside = false;
                    for v in &probe.vertices {
                        let at_travel = place(tyre_b, tyre_origin, v.coords);
                        let steered = kingpin_point + steer * (at_travel - kingpin_point);
                        let sd = fixed.solid().evaluate(&Point3::from(unplace(
                            fixed_b,
                            fixed_origin,
                            steered,
                        )));
                        if !sd.is_finite() {
                            bail!(
                                "at {travel:+.0} deg travel and {lock_deg:+.0} deg lock SDF evaluation against {member} was non-finite: {sd}"
                            );
                        }
                        if sd < 0.0 {
                            inside = true;
                            break;
                        }
                    }
                    checks += 1;
                    let pinned = ACCEPTED_TRAVEL_CLASHES.iter().any(|(m, t, l, _)| {
                        *m == member && (*t - travel).abs() < 0.5 && (*l - lock_deg).abs() < 0.5
                    });
                    match (inside, pinned) {
                        (true, false) => bail!(
                            "at {travel:+.0} deg of travel (arm at {reached:+.2}) and \
                             {lock_deg:+.0} deg of lock, the front tyre enters {member}"
                        ),
                        (false, true) => bail!(
                            "{member} is pinned as fouling at {travel:+.0} deg travel \
                             and {lock_deg:+.0} deg lock and no longer does — take it \
                             off the list rather than leaving a clash pinned that is \
                             not there"
                        ),
                        (true, true) => accepted += 1,
                        (false, false) => {}
                    }
                }
            }
        }
        println!(
            "steering vs travel: {checks} checks at {{0, +/-{BUMP_TRAVEL_DEG:.0}}} deg \
             travel x +/-{STEER_LOCK_DEG:.0} deg lock, {accepted} accepted clash(es) \
             pinned; loops closed to {worst_residual:.4} mm"
        );
        if accepted != ACCEPTED_TRAVEL_CLASHES.len() {
            bail!(
                "{accepted} of {} pinned clashes were reached — the sweep no longer \
                 visits the poses the list describes",
                ACCEPTED_TRAVEL_CLASHES.len()
            );
        }
    }

    // ── Oracle 1e: the assembly simulates, and the welds hold ───────
    //
    // Everything above reads geometry. This builds the physics model and steps
    // it, which is the only check here that the vehicle is a vehicle and not
    // just a set of shapes: `to_model` can fail on an unreachable part or one
    // with no finite bounds, and a model that is built can still go unstable.
    //
    // It also cross-checks the degree-of-freedom count against a second,
    // independent path: this file sums `JointKind::dof()`, and the physics
    // layer counts `nv` for itself.
    //
    // ⚠ What it does NOT prove. The model is stepped in free fall — no ground,
    // and contacts explicitly OFF — so this says nothing about whether the
    // vehicle stands up, rolls, or corners. It says the assembly builds — one
    // geom per part — integrates without diverging, and holds its welds and
    // its linkages. Standing it on a ground plane needs one, and a bare
    // `Plane` has no finite bounds, so a `Mechanism` cannot carry it.
    //
    // ⚠⚠ **Contacts are disabled, and this used to claim they were absent.**
    // They were not: measured, this model opens with **54 contacts** before a
    // single step. 37 of them are between bodies in the same weld group —
    // rigidly one body, unable to move relative to each other, and MuJoCo
    // filters those on `body_weldid` where sim-core filters only direct
    // parent-child. The other 17 are the assembly doing what an assembly
    // does: a ball end sits 14.4 mm inside its upright, a rider sits 24 mm
    // into a seat pan. Whether parts may interpenetrate is Oracle 1g's
    // question, asked against declared allowances; feeding it to a collision
    // solver instead let 216 contact rows push against 9 linkage rows and
    // tore the steering 31.87 mm apart, which then read as a linkage defect.
    // With them off the linkages hold to 0.0000002 mm over 20 000 steps.
    {
        let mut model = mechanism
            .to_model(SIM_RESOLUTION_MM, SIM_RESOLUTION_MM)
            .map_err(|e| anyhow::anyhow!("to_model failed: {e:?}"))?;
        model.opt.disableflags |= DisableFlags::CONTACT.bits().cast_signed();
        if dim(model.nv) != EXPECTED_DOF {
            bail!(
                "the physics model has {} degrees of freedom, this file counts \
                 {EXPECTED_DOF}",
                model.nv
            );
        }

        // A part reached only through welds cannot move relative to the root.
        // Anything past a hinge may, and does: in free fall the wheels and
        // uprights turn under their own weight, which is why measuring every
        // body indiscriminately showed 10.8 mm of "drift" that was not drift.
        let mut parent_of: HashMap<String, (String, bool)> = HashMap::new();
        for j in mechanism.joints() {
            parent_of.insert(
                j.child().to_owned(),
                (j.parent().to_owned(), j.kind().is_weld()),
            );
        }
        let welded_to_root = |start: &str| {
            let mut n = start.to_owned();
            for _ in 0..64 {
                if n == ROOT_PART {
                    return true;
                }
                match parent_of.get(&n) {
                    None => return true,
                    Some((p, true)) => n = p.clone(),
                    Some((_, false)) => return false,
                }
            }
            false
        };
        let body = |name: &str| body_id(&model, name);
        let root = body(ROOT_PART).ok_or_else(|| anyhow::anyhow!("no {ROOT_PART} body"))?;
        let rigid: Vec<(String, usize)> = mechanism
            .parts()
            .iter()
            .map(Part::name)
            .filter(|n| welded_to_root(n))
            .filter_map(|n| body(n).map(|i| (n.to_owned(), i)))
            .collect();
        if rigid.len() < 2 {
            bail!(
                "only {} bodies are welded to the root — nothing to check",
                rigid.len()
            );
        }

        // ⚠ The model's geometry must sit where the solid says. `to_model`
        // bbox-aligns an articulated part to its joint anchor unless the part
        // declares a joint origin — right for a finger segment modelled at the
        // origin, wrong for a vehicle whose solids are already placed. It was
        // displacing the front wheels 180 mm and the swingarm 188, and nothing
        // here would have noticed: the masses come from the solids, and free
        // fall has no contacts to be in the wrong place for.
        for d in &derived {
            let Some(b) = body(&d.name) else {
                bail!("no body for part {}", d.name);
            };
            let in_model = body_world(&model, b) + body_ipos(&model, b);
            let displaced = (in_model - d.world_com_mm).norm();
            if !displaced.is_finite() || displaced > MAX_GEOM_DISPLACEMENT_MM {
                bail!(
                    "part {} sits {displaced:.1} mm from its solid in the physics \
                     model — its geometry has been aligned somewhere else",
                    d.name
                );
            }
        }

        // ⚠ The mechanism's linkages must reach the model. Counting them on
        // the mechanism proves only that they were declared; if `to_model`
        // dropped them, `nv` would be unchanged — a linkage costs no degree of
        // freedom — and nothing else here would object.
        if dim(model.neq) != EXPECTED_LINKAGES {
            bail!(
                "the physics model holds {} equality constraints, and the \
                 mechanism declares {EXPECTED_LINKAGES}",
                model.neq
            );
        }

        let mut data = mujoco::make_data(&model);
        forward_checked(&model, &mut data)
            .map_err(|e| anyhow::anyhow!("forward kinematics failed: {e:?}"))?;
        // ⚠ In the ROOT'S FRAME, not merely relative to its position.
        //
        // A welded body has no joint between it and the root, so its offset in
        // the root's frame is constant by construction and any motion measured
        // here is a defect. Subtracting only `xpos[root]` leaves the root's
        // ROTATION in: the vehicle turns on its free joint, a body 380 mm off
        // centreline sweeps an arc, and that reads as drift. At a 900 mm track
        // it hid inside the tolerance; at 1750 mm it reported 2.7 mm of drift
        // for a part that cannot move.
        let in_root = |data: &MjData, b: usize| {
            body_xmat(data, root).transpose() * (body_xpos(data, b) - body_xpos(data, root))
        };
        let start: Vec<Vector3<f64>> = rigid.iter().map(|(_, b)| in_root(&data, *b)).collect();
        // The linkage's own claim: the two points it holds stay together while
        // the machine moves. cf-design proves this on a four-bar; this proves
        // it on the vehicle, where the rod ties two steering arms that the
        // joint tree leaves free of each other.
        //
        // ⚠ Measured EVERY step and kept at its worst. Reading it once at the
        // end samples a phase of whatever the assembly is doing, and the
        // defect that motivated this gate read 0.34 mm at the step it was
        // sampled and 15.19 mm five hundred steps later.
        let mut held_apart = (0.0_f64, 0usize, String::new());
        for step in 0..SIM_STEPS {
            step_checked(&model, &mut data)
                .map_err(|e| anyhow::anyhow!("step {step} failed: {e:?}"))?;
            for eq in 0..dim(model.neq) {
                let a = usize::try_from(model.eq_obj1id[eq])
                    .map_err(|_| anyhow::anyhow!("invalid eq_obj1id for equality {eq}"))?;
                let b = usize::try_from(model.eq_obj2id[eq])
                    .map_err(|_| anyhow::anyhow!("invalid eq_obj2id for equality {eq}"))?;
                let d = &model.eq_data[eq * MJ_NEQDATA..eq * MJ_NEQDATA + 6];
                let pa = body_xpos(&data, a) + body_xmat(&data, a) * Vector3::new(d[0], d[1], d[2]);
                let pb = body_xpos(&data, b) + body_xmat(&data, b) * Vector3::new(d[3], d[4], d[5]);
                let gap = (pa - pb).norm();
                if !gap.is_finite() {
                    bail!("linkage {eq} produced non-finite gap at step {step}");
                }
                if gap > held_apart.0 {
                    held_apart = (
                        gap,
                        step,
                        eq_name(&model, eq).map_or_else(|| eq.to_string(), str::to_owned),
                    );
                }
            }
        }
        if !data.xpos.iter().copied().all(f64::is_finite)
            || !data.xmat.iter().copied().all(f64::is_finite)
        {
            bail!("a body pose went non-finite within {SIM_STEPS} steps");
        }
        let mut worst = (String::new(), 0.0_f64);
        for (i, (name, b)) in rigid.iter().enumerate() {
            let drift = (in_root(&data, *b) - start[i]).norm();
            if !drift.is_finite() {
                bail!("welded body {name} produced non-finite drift");
            }
            if drift > worst.1 {
                worst = (name.clone(), drift);
            }
        }
        let (worst_gap, worst_step, worst_linkage) = held_apart;
        if !worst_gap.is_finite() || worst_gap > MAX_LINKAGE_GAP_MM {
            bail!(
                "linkage {worst_linkage} let its ends drift {worst_gap:.4} mm \
                 apart at step {worst_step} of {SIM_STEPS} — it is supposed to \
                 hold them together"
            );
        }
        println!(
            "  linkage ends held to {:.4} um at worst ({worst_linkage}, step {worst_step})",
            worst_gap * 1000.0
        );

        println!(
            "simulated {SIM_STEPS} steps: {} welded bodies, worst drift {:.1} um ({})",
            rigid.len(),
            worst.1 * 1000.0,
            worst.0
        );
        if !worst.1.is_finite() || worst.1 > MAX_WELD_DRIFT_MM {
            bail!(
                "{} moved {:.3} mm relative to the frame over {SIM_STEPS} steps — \
                 it is welded to it",
                worst.0,
                worst.1
            );
        }
    }

    // ── Oracle 2: the geometry the anchors actually describe ────────
    let axle = |name: &str| -> Result<Vector3<f64>> {
        origins
            .get(name)
            .copied()
            .ok_or_else(|| anyhow::anyhow!("no origin for {name}"))
    };
    let front_l = axle("rim_fl")?;
    let front_r = axle("rim_fr")?;
    let rear = axle("rim_r")?;
    let derived_track_mm = front_l.y - front_r.y;
    let derived_wheelbase_mm = rear.x - front_l.x;
    println!(
        "track from the anchors: {derived_track_mm:.4} mm (nominal {TRACK_MM})\n\
         wheelbase from the anchors: {derived_wheelbase_mm:.4} mm (nominal {WHEELBASE_MM})"
    );
    if !derived_track_mm.is_finite() || (derived_track_mm - TRACK_MM).abs() > 1e-9 {
        bail!(
            "the joint anchors place the front wheels {derived_track_mm} mm apart, not {TRACK_MM}"
        );
    }
    if !derived_wheelbase_mm.is_finite() || (derived_wheelbase_mm - WHEELBASE_MM).abs() > 1e-9 {
        bail!(
            "the joint anchors put the rear axle {derived_wheelbase_mm} mm aft, not {WHEELBASE_MM}"
        );
    }
    if !front_l.z.is_finite()
        || !rear.z.is_finite()
        || (front_l.z - FRONT_RADIUS_MM).abs() > 1e-9
        || (rear.z - REAR_RADIUS_MM).abs() > 1e-9
    {
        bail!(
            "an axle is not at its rolling radius: front {:.4}, rear {:.4}",
            front_l.z,
            rear.z
        );
    }

    // ── Oracle 2b: what the members are actually carrying ───────────
    //
    // ★★ The first check here that reads a LOAD. Every other oracle above is
    // geometric, kinematic or bookkeeping — they ask where parts are, whether
    // they interpenetrate, how many joints hold them. None of them can tell a
    // sound member from one an order of magnitude past yield, which is exactly
    // how the tube stock survived the re-base: the vehicle went from 108 kg to
    // 785 and every gate that could see the change fired, while the ones that
    // would have caught the sections did not exist.
    //
    // ★★★ **Gated against an ACCEPTED SET, which is not the same as ungated.**
    // Four members are knowingly past yield and re-sizing the chassis is a
    // design decision rather than a cleanup — but "knowingly" has to be worth
    // something, so the acceptance is a PIN: anything NEW going over fires,
    // an accepted member getting worse fires, and an accepted member that
    // stops being over fires too, because a stale acceptance is how a list
    // like this rots into a mute.
    //
    // ⛔ Read `cf_assembly_checks::member_load` for what it cannot see. Chief
    // among them here: the screen loads a member with its SUBTREE's weight,
    // which is right for the seat members — the driver genuinely hangs below
    // them — and wrong for anything reacted at the ground. And where two
    // parallel members share one load, the tree hands all of it to whichever
    // is the parent. Both are quantified on `ACCEPTED_OVER_YIELD`.
    //
    // ⚠ `frame_spine` is NOT scored: it hangs from a FREE joint, and a free
    // joint is not a support, so it comes back `NotSupported`. It used to read
    // 0.69x from its own mid-structure body origin — that number is gone, not
    // merely caveated. This comment asserted the opposite while the one at the
    // unmeasured check below had it right; the measurement settles it, and a
    // claim about a number that no longer exists is exactly the kind that
    // survives a sweep by being paraphrased.
    {
        let masses: MassMap = derived
            .iter()
            .map(|d| {
                (
                    d.name.clone(),
                    MassPoint {
                        kg: d.grid_kg,
                        world_com_mm: d.world_com_mm,
                    },
                )
            })
            .collect();
        // Yield, with no safety factor folded in: utilisation 1.0 is the edge
        // of the material, not the edge of good practice.
        let case = LoadCase::static_1g()
            .at_g(BUMP_G)
            .allowing("mild steel", MILD_STEEL_YIELD_MPA)
            .allowing("aluminium 6061", AL_6061_YIELD_MPA);
        let screen = member_loads(&mechanism, &origins, &masses, &case);
        let over = screen
            .members
            .iter()
            .filter(|l| l.utilisation.is_some_and(|u| u > 1.0))
            .count();
        println!(
            "\nmember screen at {BUMP_G:.0} g — {} of {} members measured \
             ({} unsupported), {over} past yield",
            screen.members.len(),
            screen.members.len() + screen.unmeasured.len(),
            screen
                .unmeasured
                .iter()
                .filter(|u| u.why.is_structural())
                .count()
        );
        for l in screen.members.iter().take(8) {
            let verdict = match l.utilisation {
                Some(u) if u > 1.0 => format!("{u:>6.1}x OVER"),
                Some(u) => format!("{u:>6.2}x"),
                None => "     --".to_owned(),
            };
            println!(
                "  {:<16} {:>7.1} kg on {:>7.1} mm lever, Z {:>7.0} mm^3 -> {:>8.0} MPa {verdict}",
                l.part, l.supported_kg, l.lever_mm, l.section_modulus_mm3, l.stress_mpa
            );
        }
        if screen.members.is_empty() {
            bail!("the member screen read nothing, so it proves nothing");
        }

        // ── The accepted set ────────────────────────────────────────
        let complaints = audit_accepted(&screen.members, ACCEPTED_OVER_YIELD, ACCEPTED_DRIFT);
        if !complaints.is_empty() {
            bail!("the member screen moved:\n  {}", complaints.join("\n  "));
        }
        println!(
            "  {} member(s) knowingly past yield, pinned; re-sizing is the next arc",
            ACCEPTED_OVER_YIELD.len()
        );
        // ⚠ Printed to three places so the pin above can be a MEASUREMENT
        // rather than a figure read off a rounded table. A pin that only
        // happens to fall inside its own tolerance is not a pin.
        for (name, was) in ACCEPTED_OVER_YIELD {
            if let Some(u) = screen
                .members
                .iter()
                .find(|l| l.part == *name)
                .and_then(|l| l.utilisation)
            {
                println!("    {name:<20} pinned {was:.3}  measured {u:.3}");
            }
        }
        // ⛔ Unmeasured is not sound. This fired on its first real run: seven
        // members were being dropped for want of interior sample points, the
        // chassis rail and both swingarms among them, while the header counted
        // only the survivors and looked clean.
        // ⛔ Unmeasured is not sound — EXCEPT where nothing the caller could
        // supply would help. A body on a free joint has no reaction to
        // cantilever against, so `frame_spine` is passed over rather than
        // scored; it used to read 0.69x from its own mid-structure origin, and
        // when heavier wheels pushed that to 1.17x a meaningless number began
        // failing a gate.
        let unfixable: Vec<String> = screen
            .unmeasured
            .iter()
            .filter(|u| !u.why.is_structural())
            .map(|u| format!("{} ({:?})", u.part, u.why))
            .collect();
        if !unfixable.is_empty() {
            bail!(
                "the member screen could not measure {} of {} members: {}",
                unfixable.len(),
                screen.members.len() + screen.unmeasured.len(),
                unfixable.join(", ")
            );
        }
    }

    // ── The budget, and what it says against the typed one ──────────
    let masses: Vec<MassItem> = derived
        .iter()
        .map(|d| {
            MassItem::new(
                d.name.clone(),
                d.grid_kg,
                d.world_com_mm.x / 1000.0,
                d.world_com_mm.z / 1000.0,
            )
        })
        .collect();
    // ⚠ Geometry comes from cf-trike, not from cf-vehicle's own sample.
    //
    // `TrikeSpec::iter1()` is cf-vehicle's illustrative spec and it still
    // describes the rideable trike this vehicle used to be. Inheriting its
    // wheelbase left a centre of gravity at 1.27 m sitting outside a 1.25 m
    // wheelbase, and cf-vehicle rightly panicked. **cf-trike owns the
    // dimensions; cf-vehicle does the analysis.**
    let geometry = TrikeSpec {
        wheelbase_m: cf_trike::WHEELBASE_MM / 1000.0,
        track_m: cf_trike::TRACK_MM / 1000.0,
        front_wheel_radius_m: cf_trike::FRONT_RADIUS_MM / 1000.0,
        rear_wheel_radius_m: cf_trike::REAR_RADIUS_MM / 1000.0,
        steering_axis_angle_deg: 90.0 - cf_trike::CASTER_DEG,
        // ⚠ Inherited from `TrikeSpec::iter1()` until now, which is
        // cf-vehicle's own illustrative sample — so the hypercar's mechanical
        // trail was being computed with a 40 mm offset belonging to a
        // different machine. cf-trike owns the geometry.
        steering_offset_m: cf_trike::KINGPIN_OFFSET_MM / 1000.0,
        masses: Vec::new(),
        ..TrikeSpec::iter1()
    };
    let spec = TrikeSpec { masses, ..geometry };
    spec.assert_well_formed();

    // ★ The second column is the ARCHITECTURAL TARGET, not a stale guess:
    // 785 kg is what the design is aiming for.
    //
    // ⚠ **What it COMPOSES to is not what the design intends.** The intent is
    // 45/55 with the centre of gravity at 240 mm. `TARGET_CG_Z_M` applies that
    // 240 to the SPRUNG mass alone, and the unsprung at 310 mm and the driver
    // at 350 pull the composite to 268 mm and the share to 46.7/53.3. Both
    // figures are honest; they are answers to different questions, and this
    // comment used to quote the intent as though it were the composition.
    //
    // ⚠ **The gap is not all work remaining.** Most of it is — no powertrain,
    // battery, body or brakes are modelled. But part of it is work WRONG: the
    // wheels are placeholders in both directions, `rim_r` a solid slug four
    // times too heavy and each front rim a bare annulus four times too light.
    // Closing the gap will move the derived column both ways.
    let typed = TrikeSpec {
        masses: vec![
            MassItem::new("target: sprung mass", 520.0, TARGET_CG_X_M, TARGET_CG_Z_M),
            MassItem::new("target: unsprung", 180.0, TARGET_CG_X_M, 0.31),
            MassItem::new("driver", 85.0, 1.05, 0.35),
        ],
        ..geometry
    };
    println!("\n{:<28} {:>12} {:>12}", "", "derived", "typed");
    let row = |label: &str, a: f64, b: f64| {
        println!("{label:<28} {a:>12.4} {b:>12.4}");
    };
    row(
        "total mass (kg)",
        spec.total_mass_kg(),
        typed.total_mass_kg(),
    );
    row("cg x (m)", spec.cg_x_m(), typed.cg_x_m());
    row("cg z (m)", spec.cg_z_m(), typed.cg_z_m());
    row(
        "paired axle share",
        spec.paired_axle_share(),
        typed.paired_axle_share(),
    );
    row(
        "rollover threshold (g)",
        rollover_threshold_g(&spec),
        rollover_threshold_g(&typed),
    );

    // ── Oracle 3: the composed budget, pinned ───────────────────────
    //
    // These are what this geometry weighs and where it balances. They are a
    // regression gate, not a design target: change a tube, change a rider,
    // and they are supposed to fire so the new numbers get read.
    //
    // ⚠ They last fired when the front wheels were given a FACE. The barrel
    // and the hub had never touched — 180 mm of nothing between them — so each
    // wheel was a floating hoop and a separate plug until the connectivity
    // check said so. Spanning them took each wheel 4.7 -> 7.6 kg, and the
    // budget moved the way the physics requires: mass forward of the front
    // axle pulls the centre of gravity forward, which raises the paired-axle
    // share, which on a tadpole raises the rollover threshold.
    // ★ The member screen did NOT move on the same change, and the pair of
    // them disagreeing is informative: nothing in the accepted set hangs off a
    // front wheel, so the two gates together localise the change to the parts
    // it touched.
    let mut drifted: Vec<String> = Vec::new();
    for (label, got, want) in [
        ("total mass (kg)", spec.total_mass_kg(), 215.248_736_972),
        ("cg x (m)", spec.cg_x_m(), 1.053_839_792),
        ("cg z (m)", spec.cg_z_m(), 0.360_435_641),
        (
            "rollover threshold (g)",
            rollover_threshold_g(&spec),
            1.462_213_972,
        ),
    ] {
        if !got.is_finite() || (got - want).abs() > want.abs() * PIN_TOLERANCE {
            // ⚠ Collected, not bailed on. These four move together whenever
            // the geometry changes, and failing at the first one costs a
            // whole run per number to read the rest.
            drifted.push(format!("{label} came out {got:.9}, pinned at {want:.9}"));
        }
    }
    if !drifted.is_empty() {
        bail!("the pinned budget moved:\n  {}", drifted.join("\n  "));
    }

    // ── How much of this is a choice? ───────────────────────────────
    //
    // ⚠ The heaviest item dominates the centre of gravity, and its height here
    // is a seat height picked while modelling, not a measurement. A threshold
    // quoted to four digits off a chosen number reads far more certain than it
    // is, so the choice is priced rather than caveated.
    if let Some(heaviest) = derived
        .iter()
        .max_by(|a, b| a.grid_kg.total_cmp(&b.grid_kg))
    {
        // ⚠ cf-vehicle asserts rather than returns: `rollover_threshold_g`,
        // `effective_cg_height_m` and `paired_axle_share` all call
        // `assert_well_formed`, which PANICS on a mass below the ground plane.
        // Probing further down than the item's own height would abort with a
        // panic trace instead of an explanation — measured at a 400 mm probe,
        // exit 101. Refuse first, in this crate's own idiom.
        if heaviest.world_com_mm.z < CG_PROBE_MM {
            bail!(
                "cannot probe {CG_PROBE_MM} mm below {}: it sits at {:.1} mm and \
                 cf-vehicle panics on a mass under the ground plane",
                heaviest.name,
                heaviest.world_com_mm.z
            );
        }
        let probe = |dz_mm: f64| {
            let shifted: Vec<MassItem> = derived
                .iter()
                .map(|d| {
                    let z_mm = if d.name == heaviest.name {
                        d.world_com_mm.z + dz_mm
                    } else {
                        d.world_com_mm.z
                    };
                    MassItem::new(
                        d.name.clone(),
                        d.grid_kg,
                        d.world_com_mm.x / 1000.0,
                        z_mm / 1000.0,
                    )
                })
                .collect();
            let s = TrikeSpec {
                masses: shifted,
                ..geometry.clone()
            };
            let track_needed =
                2.0 * s.effective_cg_height_m() * TYRE_MU / s.paired_axle_share() - s.track_m;
            (rollover_threshold_g(&s), track_needed * 1000.0)
        };
        println!(
            "\nheaviest item is {} at {:.1} kg, {:.0}% of the total, so it sets the cg.",
            heaviest.name,
            heaviest.grid_kg,
            100.0 * heaviest.grid_kg / spec.total_mass_kg()
        );
        for dz in [-CG_PROBE_MM, 0.0, CG_PROBE_MM] {
            let (threshold, track) = probe(dz);
            println!(
                "  its height {dz:+5.0} mm -> threshold {threshold:.4} g, needs {track:+7.1} mm of track"
            );
        }
    }

    let statics = StaticLoads::of(&spec);
    println!(
        "\nstatic: {:.1} N on each front wheel, {:.1} N on the rear",
        statics.per_paired_wheel_n, statics.single_wheel_n
    );
    let corner = CorneringLoads::at(&spec, 0.5);
    println!(
        "0.5 g corner: outer front {:.1} N, inner front {:.1} N",
        corner.outer_wheel_n, corner.inner_wheel_n,
    );

    // The design rule cf-vehicle documents — slide before it tips — is a
    // property of the budget, so it is a finding here, not a gate. Reporting
    // it red would make CI fail on a design question this example exists to
    // ask. ⚠ It reads differently for the two budgets, and that difference is
    // the reason this crate was written.
    for (which, s) in [("derived", &spec), ("typed", &typed)] {
        let c = CorneringLoads::at(s, 0.5);
        // Track that would put the threshold exactly at mu, from
        // threshold = share * track / (2 * h_eff).
        let track_to_clear = 2.0 * s.effective_cg_height_m() * TYRE_MU / s.paired_axle_share();
        println!(
            "{:<8} threshold {:.4} g at mu {TYRE_MU:.1} — {}; needs {:+.1} mm of track{}",
            which,
            rollover_threshold_g(s),
            if c.slides_before_it_tips(TYRE_MU) {
                "slides before it tips"
            } else {
                "TIPS BEFORE IT SLIDES"
            },
            (track_to_clear - s.track_m) * 1000.0,
            // ⚠ Conditional, so it disappears on its own once a suspension is
            // laid out: a rigid spec cannot roll, so its centre of gravity
            // never moves outboard in a corner and every threshold it reports
            // is a ceiling. cf-vehicle measures the gap — a 20 N/mm wheel rate
            // turns the typed +14.9 mm into +30.7 mm.
            if s.roll.is_none() {
                "  [RIGID — upper bound]"
            } else {
                ""
            },
        );
    }

    if let Some(dir) = out_dir {
        println!("\nmeshing the assembly:");
        export_stls(&mechanism, &origins, &metrics, &dir, tolerance_mm, pose)?;
    }

    println!("\nOK");
    Ok(())
}

/// What the accepted set has to say about a screen.
///
/// ★★ **An acceptance is a PIN, not a mute.** Three ways this speaks up, and
/// the third is the one that keeps the list honest:
///
/// 1. a member over yield that nobody accepted,
/// 2. an accepted member that got WORSE by more than `drift`,
/// 3. an accepted member that got materially BETTER while still over,
/// 4. an accepted member that is **no longer over at all** — a stale
///    acceptance is how a list like this rots back into the silence it
///    replaced. It is self-discharging: author the wheels, `swingarm` improves
///    on its own, and this says so rather than letting the old figure stand.
///
/// Plus an accepted name the screen never measured, which would otherwise read
/// as compliance.
///
/// ⚠ Extracted from the oracle so it can be gated in milliseconds. Exercising
/// it through the integration run costs four minutes a mutation, and a check
/// that expensive to test is a check that goes untested.
/// What a pinned set has to say about one measured value.
///
/// ★★ The over-yield acceptances and the declared overlaps are the SAME shape:
/// a value, the figure it was pinned at, a line it counts as over, and a drift
/// band. Both were written out longhand, and the two copies had already
/// diverged — the overlap side learned that a value straddling the line is
/// still legitimately declared, and this side had not, so a member falling to
/// 0.99x would have been told to leave a list it belongs on.
///
/// ⚠ Judgement only, no wording. The two callers measure in different units —
/// multiples of yield and shares of a part — and a shared formatter would have
/// to be told which, which is how the duplication would grow back.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Pin {
    /// Over the line, and nothing accepts it.
    Unaccepted,
    /// Accepted, and materially worse than the figure recorded.
    Worse(f64),
    /// Accepted, materially better, and still over — the pin wants re-taking.
    Better(f64),
    /// Accepted, and now clear of the line entirely.
    ///
    /// ⚠ CLEAR of it, at half, not merely under it. A value hovering at the
    /// threshold is still legitimately pinned, and demanding it stay strictly
    /// over makes the gate fire on sampling noise.
    Clear(f64),
    /// A non-finite (`NaN` or `±inf`) measured value or bound.
    NonFinite,
}

/// Judge one measured value against its pin.
const fn pin_verdict(current: f64, pinned: Option<f64>, line: f64, drift: f64) -> Option<Pin> {
    if !current.is_finite() || !line.is_finite() || !drift.is_finite() {
        return Some(Pin::NonFinite);
    }
    if let Some(was) = pinned
        && !was.is_finite()
    {
        return Some(Pin::NonFinite);
    }
    match (current > line, pinned) {
        (true, None) => Some(Pin::Unaccepted),
        (true, Some(was)) if current > was * (1.0 + drift) => Some(Pin::Worse(was)),
        (true, Some(was)) if current < was * (1.0 - drift) => Some(Pin::Better(was)),
        (false, Some(was)) if current < line / 2.0 => Some(Pin::Clear(was)),
        _ => None,
    }
}

/// Audit the over-yield acceptances against a screen.
///
/// Per-item judgement is [`pin_verdict`]; what lives here is the iteration, the
/// wording in multiples of yield, and the one rule with no analogue on the
/// overlap side — an accepted member the screen never measured at all, which
/// would otherwise read as compliance.
fn audit_accepted(members: &[MemberLoad], accepted: &[(&str, f64)], drift: f64) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for l in members {
        let Some(u) = l.utilisation else { continue };
        let pin = accepted.iter().find(|(n, _)| *n == l.part).map(|(_, k)| *k);
        let part = &l.part;
        match pin_verdict(u, pin, 1.0, drift) {
            Some(Pin::Unaccepted) => {
                out.push(format!("{part} is at {u:.3}x yield and nobody accepted it"));
            }
            Some(Pin::Worse(was)) => {
                out.push(format!("{part} was accepted at {was:.3}x, now {u:.3}x"));
            }
            Some(Pin::Better(was)) => {
                out.push(format!(
                    "{part} accepted at {was:.3}x now reads {u:.3}x, re-pin it"
                ));
            }
            Some(Pin::Clear(was)) => {
                out.push(format!(
                    "{part} accepted at {was:.3}x now reads {u:.3}x, take it out"
                ));
            }
            Some(Pin::NonFinite) => {
                out.push(format!("{part} produced non-finite utilisation: {u}"));
            }
            None => {}
        }
    }
    for (name, _) in accepted {
        if !members.iter().any(|l| l.part == *name) {
            out.push(format!(
                "{name} is accepted but the screen never measured it"
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn member(part: &str, utilisation: Option<f64>) -> MemberLoad {
        MemberLoad {
            part: part.to_owned(),
            material: "mild steel".to_owned(),
            supported_kg: 1.0,
            lever_mm: 1.0,
            load_n: 1.0,
            section_modulus_mm3: 1.0,
            stress_mpa: 1.0,
            allowable_mpa: Some(250.0),
            utilisation,
        }
    }

    /// ★★ The one judgement both pinned lists now share, gated directly.
    ///
    /// It replaced two longhand copies that had already diverged: the overlap
    /// side had learned that a value straddling the line is still legitimately
    /// declared, and the yield side had not.
    #[test]
    fn a_pin_speaks_up_four_ways_and_stays_quiet_otherwise() {
        let line = 1.0;
        let drift = 0.15;
        // Over the line with nothing accepting it.
        assert_eq!(pin_verdict(2.0, None, line, drift), Some(Pin::Unaccepted));
        // Under the line with nothing accepting it is not a finding.
        assert_eq!(pin_verdict(0.5, None, line, drift), None);
        // Accepted and holding, inside the band either way.
        assert_eq!(pin_verdict(6.5, Some(6.5), line, drift), None);
        assert_eq!(pin_verdict(7.2, Some(6.5), line, drift), None);
        assert_eq!(pin_verdict(5.9, Some(6.5), line, drift), None);
        // Accepted and materially worse, or materially better while still over.
        assert_eq!(
            pin_verdict(9.0, Some(6.5), line, drift),
            Some(Pin::Worse(6.5))
        );
        assert_eq!(
            pin_verdict(3.0, Some(6.5), line, drift),
            Some(Pin::Better(6.5))
        );
        // Accepted and now clear of the line.
        assert_eq!(
            pin_verdict(0.2, Some(6.5), line, drift),
            Some(Pin::Clear(6.5))
        );
    }

    /// ⛔⛔ The straddle. A declared value hovering just under the line is
    /// still legitimately declared — the trike's two upper-wishbone mirrors
    /// read 6.05% and 5.53% against a 6% line, and a rule of "no longer over"
    /// would have told one of them to leave a list its twin belongs on.
    #[test]
    fn a_pin_straddling_the_line_is_left_alone() {
        let line = 0.06;
        for current in [0.0605, 0.0553, 0.0301] {
            assert_eq!(
                pin_verdict(current, Some(0.061), line, 0.15),
                None,
                "{current} straddles {line} and should be left alone"
            );
        }
        // Genuinely clear of it — below half — is a different matter.
        assert_eq!(
            pin_verdict(0.02, Some(0.061), line, 0.15),
            Some(Pin::Clear(0.061))
        );
    }

    #[test]
    fn a_screen_matching_its_accepted_set_is_silent() {
        let m = [member("a", Some(6.5)), member("b", Some(0.4))];
        assert!(audit_accepted(&m, &[("a", 6.5)], 0.15).is_empty());
    }

    #[test]
    fn a_member_over_yield_that_nobody_accepted_is_reported() {
        let out = audit_accepted(&[member("a", Some(2.0))], &[], 0.15);
        assert!(
            out.len() == 1 && out[0].contains("nobody accepted"),
            "{out:?}"
        );
    }

    #[test]
    fn an_accepted_member_that_got_worse_is_reported() {
        let out = audit_accepted(&[member("a", Some(8.0))], &[("a", 6.5)], 0.15);
        assert!(out.len() == 1 && out[0].contains("now 8.000x"), "{out:?}");
        assert!(
            audit_accepted(&[member("a", Some(7.2))], &[("a", 6.5)], 0.15).is_empty(),
            "inside the drift it should stay quiet"
        );
    }

    /// ⛔ The arm that was missing. An acceptance that improves without
    /// crossing back under yield would otherwise keep its old figure forever —
    /// and the doc above the accepted set promised this fires.
    #[test]
    fn an_accepted_member_that_improved_but_is_still_over_is_reported() {
        let out = audit_accepted(&[member("a", Some(3.0))], &[("a", 6.5)], 0.15);
        assert!(out.len() == 1 && out[0].contains("re-pin"), "{out:?}");
        // Inside the drift band it stays quiet — this is a re-pin prompt, not
        // a tripwire on sampling noise.
        assert!(
            audit_accepted(&[member("a", Some(6.0))], &[("a", 6.5)], 0.15).is_empty(),
            "a 8% improvement is inside the band and should be silent"
        );
    }

    /// ★★★ The clause that stops the list rotting into a mute.
    #[test]
    fn an_accepted_member_that_is_no_longer_over_is_reported() {
        let out = audit_accepted(&[member("a", Some(0.4))], &[("a", 6.5)], 0.15);
        assert!(out.len() == 1 && out[0].contains("take it out"), "{out:?}");
    }

    #[test]
    fn an_accepted_member_the_screen_never_measured_is_reported() {
        let out = audit_accepted(&[member("b", Some(0.2))], &[("a", 6.5)], 0.15);
        assert!(
            out.len() == 1 && out[0].contains("never measured"),
            "{out:?}"
        );
    }

    /// ⚠ An unscored member — no allowable declared — is not a finding.
    #[test]
    fn a_member_with_no_utilisation_is_passed_over() {
        assert!(audit_accepted(&[member("a", None)], &[], 0.15).is_empty());
    }

    #[test]
    fn a_non_finite_value_is_reported() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(pin_verdict(bad, None, 1.0, 0.15), Some(Pin::NonFinite));
            assert_eq!(pin_verdict(bad, Some(6.5), 1.0, 0.15), Some(Pin::NonFinite));
            let out = audit_accepted(&[member("a", Some(bad))], &[("a", 6.5)], 0.15);
            assert!(
                out.len() == 1 && out[0].contains("non-finite"),
                "expected non-finite objection for {bad:?}, got {out:?}"
            );
        }
    }
}
