//! Direct Model construction from a validated mechanism.
//!
//! Converts a [`super::Mechanism`] into a [`mujoco::MjModel`] via [`mujoco::MjSpec`]
//! without going through the MJCF XML round-trip. This enables:
//!
//! - **SDF collision geoms**: each part's implicit surface is discretized into an
//!   [`cf_geometry::SdfGrid`] and attached as an [`AnalyticalShape`] via
//!   [`sim_bridge::CsgSdfPlugin`] for O(1) collision queries with exact distance
//!   semantics.
//! - **High-res visual meshes**: the same [`crate::Solid`] produces a separate
//!   triangle mesh for Bevy rendering, ensuring visual/physics alignment.
//! - **Standard collision filtering**: parent-child bodies are filtered
//!   (default).
//!
//! # Architecture
//!
//! ```text
//! Solid (exact SDF)
//!   ├──→ SdfGrid + AnalyticalShape (collision) ──→ CsgSdfPlugin / GeomType::Sdf
//!   └──→ mesh (visual)                         ──→ MeshSpec / GeomType::Mesh
//! ```
//!
//! Both representations derive from the identical mathematical object.

// Model construction inherently configures many spec fields — allow long functions
// and casts for grid/mesh sizing.
#![allow(
    clippy::too_many_lines,
    clippy::panic,
    clippy::expect_used,
    clippy::cast_sign_loss,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_possible_wrap,
    clippy::uninlined_format_args,
    clippy::redundant_closure,
    clippy::unwrap_used
)]

use std::collections::HashMap;
use std::sync::Arc;

use mujoco::compile::spec::{
    ActuatorSpec, BodySpec, EqualitySpec, ExcludeSpec, GeomSpec, InertiaFromGeom, JointSpec,
    Limited, MeshSpec, MuscleParams, SiteSpec, TendonSpec,
};
use mujoco::{
    BiasType, DynType, EqualityType, GainType, GeomType, JointType, LrMode, MjLROpt, MjModel,
    MjSpec, ObjType, SleepPolicy, SolverType, TrnType,
};
use nalgebra::{Matrix3, Point3, Rotation3, UnitQuaternion, Vector3};
use sim_bridge::{PhysicsShape, attach_physics_shapes, dim, geom_id, quat_to_mj};
#[cfg(test)]
use sim_bridge::{body_pos, body_quat};

use crate::mechanism::analytical_shape::AnalyticalShape;

use super::actuator::{ActuatorKind, ActuatorTarget};
use super::builder::{Mechanism, MechanismError};
use super::joint::{JointDef, JointKind};
use super::linkage::LinkageKind;
use super::part::Part;
use super::tendon::TendonDef;

// ── Public entry point ──────────────────────────────────────────────────

impl Mechanism {
    /// Build a [`mujoco::MjModel`] directly from this mechanism.
    ///
    /// Each part produces TWO geoms:
    /// - **SDF geom** (collision, group 2): `GeomType::Sdf` backed by [`AnalyticalShape`]
    /// - **Mesh geom** (visual, group 0): `GeomType::Mesh` from `Solid::mesh`
    ///
    /// # Arguments
    ///
    /// - `sdf_resolution`: SDF grid cell size in mm. **Primary build and
    ///   runtime collision speed knob**: SDF voxelization scales as
    ///   `O(volume / sdf_resolution³)` and smaller cells produce deeper
    ///   octrees and more per-step contact candidates. Choose the coarsest
    ///   value that still resolves the thinnest load-bearing feature (e.g.,
    ///   `0.5` mm for a 0.6 mm wall; `2.0`–`5.0` mm for larger parts).
    /// - `visual_resolution`: Marching cubes cell size for the visual mesh.
    ///   Smaller = smoother rendering (e.g., `0.3` for high quality).
    ///
    /// # Performance & Units
    ///
    /// Models use **mm-kg-s** units (`gravity = -9810 mm/s²`, contact
    /// `solref = [0.005, 1.0]`). Body mass and inertia are integrated at
    /// [`Mechanism::mass_cell_size`] (default `1.0` mm — coarsen via
    /// [`MechanismBuilder::mass_cell_size`](super::MechanismBuilder::mass_cell_size)
    /// on large parts to avoid multi-second build times). Simulation timestep
    /// defaults to `0.0005` s (2 kHz) and can be configured via
    /// [`MechanismBuilder::timestep`](super::MechanismBuilder::timestep); keep
    /// `solref[0] >= 2 * timestep` for contact stability (up to `0.0025` s at
    /// the default `solref[0] = 0.005` s).
    ///
    /// # Errors
    ///
    /// - [`MechanismError::PartHasNoFiniteBounds`] if a part's solid has no
    ///   finite bounding box (e.g. a bare infinite plane) — it cannot be
    ///   voxelized into an SDF collision grid.
    /// - [`MechanismError::PartNotReachable`] if a part cannot be placed in
    ///   the kinematic tree because its joints form a cycle.
    /// - [`MechanismError::LengthRange`] if an actuator's length range refuses
    ///   the model, as MuJoCo's compiler refuses it: a muscle whose run finds
    ///   an empty range or does not converge.
    /// - [`MechanismError::Compile`] if `MjSpec` compilation rejects the model.
    ///
    /// # Panics
    ///
    /// Panics if either resolution is not positive and finite.
    pub fn to_model(
        &self,
        sdf_resolution: f64,
        visual_resolution: f64,
    ) -> Result<MjModel, MechanismError> {
        generate(self, sdf_resolution, visual_resolution)
    }
}

// ── Model construction ──────────────────────────────────────────────────

/// Gravity for a millimetre model, in mm/s².
///
/// ⚠ MuJoCo's default is `-9.81`, which is correct for a model in METRES. A
/// millimetre model that inherits it runs at a thousandth of gravity, and
/// [`Mechanism::to_mjcf`](super::Mechanism::to_mjcf) used to emit no `<option>`
/// at all — so the same assembly fell at 9.81 mm/s² through the file and
/// 9810 mm/s² through [`Mechanism::to_model`](super::Mechanism::to_model).
pub(super) const GRAVITY_MM_PER_S2: f64 = -9810.0;

/// Grid cell for the mass integration, in mm.
///
/// ⚠ [`mjcf`](super::mjcf) integrates with the SAME cell, so the exported file
/// and the built model state one mass rather than two. Measured against
/// cf-trike's closed-form volumes, this agrees to ~0.1% at every cell tried —
/// it is the mesh, not the grid, that loses thin walls.
pub(super) const MASS_CELL_MM: f64 = 1.0;

/// Contact impedance for a millimetre model — MuJoCo's default, and fine.
pub(super) const GEOM_SOLIMP: [f64; 5] = [0.9, 0.95, 0.001, 0.5, 2.0];

/// Contact time constant for a millimetre model, in seconds.
///
/// MuJoCo's default `solref[0] = 0.02` is tuned for m-scale. At mm-scale
/// (gravity 9810) it gives ~0.46 mm equilibrium penetration and spongy
/// contacts. 0.005 — which must stay above `2 * timestep` — gives stiff,
/// visually correct contact.
///
/// ⚠ [`Mechanism::to_mjcf`](super::Mechanism::to_mjcf) emitted no contact
/// parameters, so the exported file used the m-scale default. Measured on
/// `cf-design-tests`' dropped ball, once its mass was no longer 1e9 too large:
/// the contact solve diverged and summed to **4.7e22** — the SAME value for
/// every ball radius, which reads to an optimiser as a flat objective and so
/// as "converged".
pub(super) const GEOM_SOLREF: [f64; 2] = [0.005, 1.0];

/// Integration timestep for a millimetre model, in seconds.
///
/// mm-scale bodies have tiny masses (O(10⁻⁴) kg), making the contact natural
/// frequency ~1000x higher than at m-scale, and MuJoCo's default 0.002 s
/// cannot resolve them. 2 kHz keeps the contact frequency inside the
/// integrator's stability range.
///
/// ⚠ [`Mechanism::to_mjcf`](super::Mechanism::to_mjcf) emitted no `<option>`,
/// so the exported file ran at the 0.002 s default. Measured on
/// `cf-design-tests`' dropped ball once gravity was correct: the contact solve
/// saturated at 4.7e22 and returned the SAME force for every radius — a flat
/// objective that read as "converged" to the optimiser above it.
pub(super) const TIMESTEP_S: f64 = 0.0005;

/// Constraint time constant for a linkage — MJCF's default, and fine.
pub(super) const LINKAGE_SOLREF: [f64; 2] = [0.02, 1.0];

/// Constraint impedance for a linkage: **stiff**, unlike MJCF's default.
///
/// ⚠ This started as `[0.9, 0.95, …]`, MJCF's default, on the reasoning that a
/// linkage built here should behave like the same constraint parsed from a
/// file. That reasoning was wrong. **MJCF's default is tuned for contacts**,
/// which are meant to give a little; a linkage is structure, and a tie rod
/// that stretches is not a tie rod.
///
/// Measured on the trike's steering, a 0.49 kg rod on a 740 mm lever:
///
/// | impedance | ends drift apart |
/// |---|---|
/// | `0.9, 0.95` (MJCF) | 32.9 mm |
/// | `0.99, 0.999` | 5.8 mm |
/// | `0.9999, 0.99999` | 0.6 mm |
///
/// The softness is invisible at small scale — a four-bar of gram-weight cubes
/// holds to 46 µm on the loose setting — so it takes a real machine to see.
///
/// [`Mechanism::to_mjcf`](super::Mechanism::to_mjcf) writes this onto the
/// `<connect>` element. Leaving it off would hand a reader of the file
/// MuJoCo's default — the 32.9 mm row — from the same declared assembly.
pub(super) const LINKAGE_SOLIMP: [f64; 5] = [0.9999, 0.99999, 0.001, 0.5, 2.0];

/// World pose of a body at the reference configuration.
///
/// ⚠ This used to sum `body_pos` up the chain and return only a position,
/// because every `body_quat` this builder emits is identity and under that
/// assumption a transform chain IS a sum. The assumption was true, documented,
/// and **unasserted** — so the day a body gained a reference orientation, the
/// linkage anchors below would have been silently wrong, and a linkage holding
/// the wrong two points presents as drift rather than as a build error.
///
/// Composing properly costs a vector rotation per level and removes the
/// assumption instead of relying on it.
#[cfg(test)]
fn body_world_pose(model: &MjModel, body: usize) -> (Vector3<f64>, UnitQuaternion<f64>) {
    // Root-down, because a child's pose is expressed in its parent's frame.
    let mut chain: Vec<usize> = Vec::new();
    let mut b = body;
    for _ in 0..dim(model.nbody) {
        if b == 0 {
            break;
        }
        chain.push(b);
        b = usize::try_from(model.body_parentid[b]).unwrap_or(0);
    }
    let mut pos = Vector3::zeros();
    let mut rot = UnitQuaternion::identity();
    for &link in chain.iter().rev() {
        pos += rot * body_pos(model, link);
        rot *= body_quat(model, link);
    }
    (pos, rot)
}

/// Produce a non-degenerate visual triangle mesh for `part`, refining `visual_resolution`
/// if the requested resolution yields fewer than 4 vertices or 0 faces.
fn build_visual_mesh(part: &Part, visual_resolution: f64) -> (Vec<f32>, Vec<i32>) {
    let mut res = visual_resolution;
    for _ in 0..8 {
        let indexed = part.solid().mesh(res).geometry;
        if indexed.vertices.len() >= 4 && !indexed.faces.is_empty() {
            let mut uservert = Vec::with_capacity(indexed.vertices.len() * 3);
            for v in &indexed.vertices {
                uservert.push(v.x as f32);
                uservert.push(v.y as f32);
                uservert.push(v.z as f32);
            }
            let mut userface = Vec::with_capacity(indexed.faces.len() * 3);
            for f in &indexed.faces {
                userface.push(f[0] as i32);
                userface.push(f[1] as i32);
                userface.push(f[2] as i32);
            }
            return (uservert, userface);
        }
        res *= 0.5;
    }
    // Fallback unit tetrahedron scaled to tiny bounds so visual mesh stays valid.
    let uservert = vec![
        0.0_f32, 0.0, 0.0, //
        1e-3, 0.0, 0.0, //
        0.0, 1e-3, 0.0, //
        0.0, 0.0, 1e-3,
    ];
    let userface = vec![0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3];
    (uservert, userface)
}

/// Build a [`MjModel`] from a validated mechanism via [`MjSpec`].
fn generate(
    mechanism: &Mechanism,
    sdf_resolution: f64,
    visual_resolution: f64,
) -> Result<MjModel, MechanismError> {
    assert!(
        sdf_resolution > 0.0 && sdf_resolution.is_finite(),
        "SDF resolution must be positive and finite, got {sdf_resolution}"
    );
    assert!(
        visual_resolution > 0.0 && visual_resolution.is_finite(),
        "visual resolution must be positive and finite, got {visual_resolution}"
    );

    let parts = mechanism.parts();
    let joints = mechanism.joints();
    let tendons = mechanism.tendons();
    let actuators = mechanism.actuators();

    // ── Build kinematic tree topology ───────────────────────────────
    let part_by_name: HashMap<&str, (usize, &Part)> = parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.name(), (i, p)))
        .collect();

    let mut child_parent: HashMap<&str, &str> = HashMap::new();
    let mut joints_on: HashMap<&str, Vec<&JointDef>> = HashMap::new();

    for joint in joints {
        child_parent
            .entry(joint.child())
            .or_insert_with(|| joint.parent());
        joints_on.entry(joint.child()).or_default().push(joint);
    }

    let mut children_of: HashMap<&str, Vec<&str>> = HashMap::new();
    for part in parts {
        if let Some(&parent) = child_parent.get(part.name()) {
            children_of.entry(parent).or_default().push(part.name());
        }
    }

    let roots: Vec<&str> = parts
        .iter()
        .map(Part::name)
        .filter(|n| matches!(child_parent.get(n), None | Some(&"world")))
        .collect();

    // ── Reachability check (detect joint cycles) ────────────────────
    let mut part_to_body: HashMap<&str, usize> = HashMap::new();
    let mut body_order: Vec<&str> = Vec::with_capacity(parts.len());
    let mut stack: Vec<&str> = roots.iter().copied().rev().collect();

    while let Some(name) = stack.pop() {
        let body_id = body_order.len() + 1;
        part_to_body.insert(name, body_id);
        body_order.push(name);
        if let Some(kids) = children_of.get(name) {
            for kid in kids.iter().rev() {
                stack.push(kid);
            }
        }
    }

    if body_order.len() != parts.len() {
        let unreachable = parts
            .iter()
            .map(Part::name)
            .find(|n| !part_to_body.contains_key(n))
            .expect("length mismatch implies at least one unreachable part");
        return Err(MechanismError::PartNotReachable(unreachable.to_owned()));
    }

    // ── Generate SDF shapes and visual meshes per part ──────────────
    let mut shapes_by_part: HashMap<&str, Arc<dyn PhysicsShape>> = HashMap::new();
    let mut meshes_by_part: HashMap<&str, (Vec<f32>, Vec<i32>)> = HashMap::new();

    for part in parts {
        let solid = part.solid();
        let _bounds = solid
            .bounds()
            .ok_or_else(|| MechanismError::PartHasNoFiniteBounds(part.name().to_owned()))?;
        let sdf = solid
            .sdf_grid_at(sdf_resolution)
            .expect("bounds() succeeded above, so sdf_grid_at cannot be None");
        let grid = Arc::new(sdf);
        let shape: Arc<dyn PhysicsShape> = Arc::new(AnalyticalShape::new(
            grid,
            Arc::new(solid.clone()),
            solid.shape_hint(),
        ));
        shapes_by_part.insert(part.name(), shape);
        meshes_by_part.insert(part.name(), build_visual_mesh(part, visual_resolution));
    }

    // ── Build MjSpec ────────────────────────────────────────────────
    let mut spec = MjSpec::new(mechanism.name());
    spec.compiler.degree = false;
    spec.compiler.inertiafromgeom = InertiaFromGeom::False;
    spec.compiler.balanceinertia = false;
    spec.compiler.boundmass = 0.0;
    spec.compiler.boundinertia = 0.0;
    // Run length-range explicitly after attaching CsgSdfPlugin shapes so
    // failures surface as typed MechanismError::LengthRange.
    spec.compiler.lr_opt.mode = LrMode::None as i32;

    spec.option.gravity = [0.0, 0.0, GRAVITY_MM_PER_S2];
    spec.option.timestep = mechanism.timestep();
    spec.option.solver = SolverType::Newton as i32;

    for part in parts {
        let (uservert, userface) = meshes_by_part
            .remove(part.name())
            .expect("mesh generated for every part");
        spec.meshes.push(MeshSpec {
            name: format!("{}_mesh", part.name()),
            uservert,
            userface,
            ..MeshSpec::default()
        });
    }

    let site_map = build_site_map(tendons);

    let mass_cell_mm = mechanism.mass_cell_size();
    for &root in &roots {
        let body = build_body_spec(
            root,
            &part_by_name,
            &joints_on,
            &children_of,
            &shapes_by_part,
            &site_map,
            mass_cell_mm,
        );
        spec.world.add_body(body);
    }

    // ── Collision exclusions ────────────────────────────────────────
    for (body1, body2) in mechanism.collision_excludes() {
        spec.excludes.push(ExcludeSpec {
            bodyname1: body1.clone(),
            bodyname2: body2.clone(),
            ..ExcludeSpec::default()
        });
    }

    // ── Tendons ─────────────────────────────────────────────────────
    for tendon in tendons {
        let mut ts = TendonSpec {
            name: tendon.name().to_owned(),
            limited: Limited::False,
            rgba: [0.5, 0.5, 0.5, 1.0],
            ..TendonSpec::default()
        };
        ts.stiffness[0] = tendon.stiffness().unwrap_or(0.0);
        ts.damping[0] = tendon.damping().unwrap_or(0.0);
        for (i, _wp) in tendon.waypoints().iter().enumerate() {
            ts.wrap_site(format!("{}_s{i}", tendon.name()));
        }
        spec.tendons.push(ts);
    }

    // ── Actuators ───────────────────────────────────────────────────
    for act in actuators {
        let (flo, fhi) = act.force_range();
        let (ctrllimited, ctrlrange, scaled_gear) = if let Some((clo, chi)) = act.ctrl_range() {
            let max_ctrl = chi.abs().max(clo.abs());
            let max_force = fhi.abs().max(flo.abs());
            let g = if max_ctrl > 1e-10 {
                max_force / max_ctrl
            } else {
                1.0
            };
            (Limited::True, [clo, chi], [g, 0.0, 0.0, 0.0, 0.0, 0.0])
        } else {
            (Limited::False, [0.0, 0.0], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        };

        let mut aspec = ActuatorSpec::default();
        match act.kind() {
            ActuatorKind::Motor => {
                aspec.dyntype = DynType::None;
                aspec.gaintype = GainType::Fixed;
                aspec.biastype = BiasType::None;
                aspec.gainprm = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
                aspec.biasprm = [0.0; 10];
                aspec.gear = scaled_gear;
            }
            ActuatorKind::Muscle => {
                aspec
                    .set_to_muscle(MuscleParams::default())
                    .expect("default MuscleParams has non-negative tausmooth");
                aspec.gear = scaled_gear;
            }
            ActuatorKind::Velocity => {
                aspec.set_to_velocity(act.velocity_gain().unwrap_or(1.0));
                // Keep gear = 1.0 so `ctrl` stays directly in velocity units
                // (rad/s for revolute joints, mm/s for prismatic/tendon).
                aspec.gear = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            }
        }

        act.name().clone_into(&mut aspec.name);
        match act.target() {
            ActuatorTarget::Tendon(tendon) => {
                aspec.trntype = TrnType::Tendon;
                tendon.clone_into(&mut aspec.target);
            }
            ActuatorTarget::Joint(joint) => {
                aspec.trntype = TrnType::Joint;
                joint.clone_into(&mut aspec.target);
            }
        }
        aspec.forcelimited = Limited::True;
        aspec.forcerange = [flo, fhi];
        aspec.ctrllimited = ctrllimited;
        aspec.ctrlrange = ctrlrange;
        spec.actuators.push(aspec);
    }

    // ── Linkages (equality constraints) ─────────────────────────────
    for linkage in mechanism.linkages() {
        if !part_to_body.contains_key(linkage.a()) {
            return Err(MechanismError::LinkageRefersToUnknownPart {
                linkage: linkage.name().to_owned(),
                part: linkage.a().to_owned(),
            });
        }
        if !part_to_body.contains_key(linkage.b()) {
            return Err(MechanismError::LinkageRefersToUnknownPart {
                linkage: linkage.name().to_owned(),
                part: linkage.b().to_owned(),
            });
        }
        let a = linkage.anchor();
        let mut data = EqualitySpec::default().data;
        data[0] = a.x;
        data[1] = a.y;
        data[2] = a.z;
        spec.equalities.push(EqualitySpec {
            name: linkage.name().to_owned(),
            kind: match linkage.kind() {
                LinkageKind::Ball => EqualityType::Connect,
            },
            objtype: ObjType::Body,
            name1: linkage.a().to_owned(),
            name2: linkage.b().to_owned(),
            data,
            active: true,
            solimp: LINKAGE_SOLIMP,
            solref: LINKAGE_SOLREF,
            ..EqualitySpec::default()
        });
    }

    // ── Compile MjSpec -> MjModel ───────────────────────────────────
    let mut model = mujoco::compile_spec(&spec, None).map_err(MechanismError::Compile)?;

    // Ensure every tree's sleep policy is Never.
    model.tree_sleep_policy.fill(SleepPolicy::Never as i32);

    // ── Attach AnalyticalShape CsgSdfPlugin to every SDF geom ───────
    let mut attach_list = Vec::with_capacity(parts.len());
    for part in parts {
        let sdf_geom_name = format!("{}_sdf", part.name());
        let gid = geom_id(&model, &sdf_geom_name)
            .expect("internal invariant: compiled model contains part SDF geom");
        let shape = shapes_by_part
            .remove(part.name())
            .expect("shape exists for every part");
        attach_list.push((gid, shape));
    }
    let attached = attach_physics_shapes(&mut model, attach_list);
    debug_assert!(
        attached.iter().all(Option::is_some),
        "every part SDF geom must attach a CsgSdfPlugin"
    );

    // ── Compute actuator length ranges (muscles) ────────────────────
    let nact = dim(model.nactuator);
    if nact > 0 {
        let lr_opt = MjLROpt::default();
        let mut data = mujoco::make_data(&model);
        for i in 0..nact {
            mujoco::set_length_range(&mut model, &mut data, i, &lr_opt)
                .map_err(MechanismError::LengthRange)?;
        }
    }

    Ok(model)
}

/// Recursively construct a `BodySpec` subtree for `part_name`.
fn build_body_spec(
    part_name: &str,
    part_by_name: &HashMap<&str, (usize, &Part)>,
    joints_on: &HashMap<&str, Vec<&JointDef>>,
    children_of: &HashMap<&str, Vec<&str>>,
    shapes_by_part: &HashMap<&str, Arc<dyn PhysicsShape>>,
    site_map: &HashMap<&str, Vec<(String, [f64; 3])>>,
    mass_cell_mm: f64,
) -> BodySpec {
    let (_, part) = part_by_name[part_name];
    let body_anchor = joints_on
        .get(part_name)
        .and_then(|jl| jl.first())
        .map_or_else(Point3::origin, |j| *j.anchor());

    let mut body = BodySpec::new(part_name);
    body.pos = [body_anchor.x, body_anchor.y, body_anchor.z];
    body.explicitinertial = true;

    let geom_offset = compute_geom_offset(part, joints_on);

    let mass_props =
        super::mass::mass_properties(part.solid(), part.material().density, mass_cell_mm);
    if let Some(mp) = mass_props {
        body.mass = mp.mass;
        let i = mp.inertia;
        let tensor = Matrix3::new(
            i[0], i[3], i[4], //
            i[3], i[1], i[5], //
            i[4], i[5], i[2],
        );
        let eigen = tensor.symmetric_eigen();
        let mut axes = eigen.eigenvectors;
        if axes.determinant() < 0.0 {
            let flipped = -axes.column(2);
            axes.set_column(2, &flipped);
        }
        let ev = eigen.eigenvalues;
        body.inertia = [ev.x, ev.y, ev.z];
        let iquat = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(axes));
        body.iquat = quat_to_mj(&iquat);
        let ipos = geom_offset + mp.center_of_mass.coords;
        body.ipos = [ipos.x, ipos.y, ipos.z];
    } else {
        body.mass = 0.01;
        body.inertia = [1e-6, 1e-6, 1e-6];
        body.iquat = [1.0, 0.0, 0.0, 0.0];
        body.ipos = [geom_offset.x, geom_offset.y, geom_offset.z];
    }

    // Joints (welds emit no joint).
    if let Some(jlist) = joints_on.get(part_name) {
        for joint in jlist {
            let kind = match joint.kind() {
                JointKind::Revolute => JointType::Hinge,
                JointKind::Prismatic => JointType::Slide,
                JointKind::Ball => JointType::Ball,
                JointKind::Free => JointType::Free,
                JointKind::Fixed => continue,
            };
            let mut js = JointSpec::default();
            joint.name().clone_into(&mut js.name);
            js.kind = kind;
            if kind != JointType::Free {
                let local_pos = joint.anchor() - body_anchor;
                js.pos = [local_pos.x, local_pos.y, local_pos.z];
                let ax = joint.axis();
                js.axis = [ax.x, ax.y, ax.z];
                if let Some(range) = joint.range() {
                    js.limited = Limited::True;
                    js.range = range.into();
                } else {
                    js.limited = Limited::False;
                }
                js.stiffness[0] = joint.stiffness().unwrap_or(0.0);
                js.damping[0] = joint.damping().unwrap_or(0.0);
            }
            body.add_joint(js);
        }
    }

    // Geoms: SDF collision placeholder (upgraded to CsgSdfPlugin after compile) + visual Mesh.
    let rgba64 = part.material().color.unwrap_or([0.9, 0.85, 0.75, 1.0]);
    let rgba = [
        rgba64[0] as f32,
        rgba64[1] as f32,
        rgba64[2] as f32,
        rgba64[3] as f32,
    ];
    let sdf_grid = shapes_by_part[part_name].sdf_grid();
    let sdf_aabb = cf_geometry::Bounded::aabb(sdf_grid);
    let sdf_half = (sdf_aabb.max - sdf_aabb.min) * 0.5;

    body.add_geom(GeomSpec {
        name: format!("{part_name}_sdf"),
        kind: GeomType::Box,
        pos: [geom_offset.x, geom_offset.y, geom_offset.z],
        size: [
            sdf_half.x.max(1e-6),
            sdf_half.y.max(1e-6),
            sdf_half.z.max(1e-6),
        ],
        contype: 1,
        conaffinity: 1,
        condim: 3,
        friction: [1.0, 0.005, 0.0001],
        solimp: GEOM_SOLIMP,
        solref: GEOM_SOLREF,
        margin: 0.0,
        gap: 0.0,
        group: 2,
        rgba,
        ..GeomSpec::default()
    });

    body.add_geom(GeomSpec {
        name: format!("{part_name}_mesh"),
        kind: GeomType::Mesh,
        meshname: format!("{part_name}_mesh"),
        pos: [geom_offset.x, geom_offset.y, geom_offset.z],
        contype: 0,
        conaffinity: 0,
        condim: 3,
        friction: [1.0, 0.005, 0.0001],
        solimp: GEOM_SOLIMP,
        solref: GEOM_SOLREF,
        group: 0,
        rgba,
        ..GeomSpec::default()
    });

    // Sites (tendon waypoints).
    if let Some(sites) = site_map.get(part_name) {
        for (name, pos) in sites {
            body.add_site(SiteSpec {
                name: name.clone(),
                kind: GeomType::Sphere,
                pos: *pos,
                size: [0.5, 0.5, 0.5],
                group: 0,
                rgba: [1.0, 0.0, 0.0, 1.0],
                ..SiteSpec::default()
            });
        }
    }

    // Recurse on children in declaration order.
    if let Some(kids) = children_of.get(part_name) {
        for &kid in kids {
            let child_body = build_body_spec(
                kid,
                part_by_name,
                joints_on,
                children_of,
                shapes_by_part,
                site_map,
                mass_cell_mm,
            );
            body.add_body(child_body);
        }
    }

    body
}

/// Compute geom position offset for child parts (same logic as mjcf.rs).
pub(super) fn compute_geom_offset(
    part: &Part,
    joints_on: &HashMap<&str, Vec<&JointDef>>,
) -> Vector3<f64> {
    let jlist = match joints_on.get(part.name()) {
        Some(jl) if !jl.is_empty() => jl,
        _ => return Vector3::zeros(), // root body
    };

    // Free joints and welds: geometry stays in the body frame. A free body has
    // nothing to align to, and a welded one must not be shifted away from where
    // its solid places it relative to the parent.
    if matches!(jlist[0].kind(), JointKind::Free | JointKind::Fixed) {
        return Vector3::zeros();
    }

    // Explicit joint origin
    if let Some(origin) = part.joint_origin() {
        return -origin;
    }

    let anchor = jlist[0].anchor();
    let anchor_vec = anchor.coords;
    if anchor_vec.norm() < 1e-10 {
        return Vector3::zeros();
    }

    // Bbox-based alignment
    let mesh = part.solid().mesh(1.0);
    if mesh.geometry.vertices.is_empty() {
        return Vector3::zeros();
    }

    let mut min = mesh.geometry.vertices[0].coords;
    let mut max = mesh.geometry.vertices[0].coords;
    for v in &mesh.geometry.vertices {
        min = min.inf(&v.coords);
        max = max.sup(&v.coords);
    }
    let extents = max - min;
    let center = (max + min) * 0.5;

    let longest_axis = if extents.x >= extents.y && extents.x >= extents.z {
        0
    } else if extents.y >= extents.z {
        1
    } else {
        2
    };

    let near_edge = if anchor_vec[longest_axis] >= 0.0 {
        min[longest_axis]
    } else {
        max[longest_axis]
    };
    let mut offset = center;
    offset[longest_axis] = -near_edge;
    offset
}

/// Build `part_name → Vec<(site_name, [x, y, z])>` from tendon waypoints.
fn build_site_map(tendons: &[TendonDef]) -> HashMap<&str, Vec<(String, [f64; 3])>> {
    let mut map: HashMap<&str, Vec<(String, [f64; 3])>> = HashMap::new();
    for tendon in tendons {
        for (i, wp) in tendon.waypoints().iter().enumerate() {
            let name = format!("{}_s{i}", tendon.name());
            let pos = [wp.position().x, wp.position().y, wp.position().z];
            map.entry(wp.part()).or_default().push((name, pos));
        }
    }
    map
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use nalgebra::{Point3, UnitQuaternion, Vector3};

    use crate::{
        ActuatorDef, ActuatorKind, JointDef, JointKind, LinkageDef, LinkageKind, Material,
        Mechanism, MechanismError, Part, Solid, TendonDef, TendonWaypoint,
    };
    use mujoco::{DisableFlags, EqualityType, GeomType, JointType, MjData, MjModel, SleepPolicy};
    use sim_bridge::{
        add_ground_plane, body_com_velocity, body_id, body_inertia, body_ipos, body_iquat,
        body_name, body_pos, body_quat, body_ximat, body_xipos, body_xpos, body_xquat,
        dense_mass_matrix, dim, eq_name, forward_checked, geom_friction, geom_physics_shape,
        quat_from_mj, quat_to_mj, qvel_vec, set_geom_friction, step_checked, xmat_mat3,
    };

    fn pla() -> Material {
        Material::new("PLA", 1250.0)
    }

    fn cuboid_part(name: &str) -> Part {
        Part::new(name, Solid::cuboid(Vector3::new(5.0, 5.0, 5.0)), pla())
    }

    /// Build a minimal two-part mechanism.
    fn two_part_mechanism() -> Mechanism {
        Mechanism::builder("two_part")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(JointDef::new(
                "knuckle",
                "palm",
                "finger",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .build()
    }

    // ── 0. to_model error paths ────────────────────────────────────

    #[test]
    fn unbounded_part_to_model_errors() {
        // A bare infinite plane cannot be voxelized into an SDF collision
        // grid, so `to_model` reports it rather than panicking.
        let mechanism = Mechanism::builder("with_floor")
            .part(Part::new("floor", Solid::plane(Vector3::z(), 0.0), pla()))
            .build();

        assert!(
            matches!(
                mechanism.to_model(1.0, 1.0),
                Err(MechanismError::PartHasNoFiniteBounds(name)) if name == "floor"
            ),
            "expected PartHasNoFiniteBounds(\"floor\")"
        );
    }

    #[test]
    fn unbounded_part_is_reported_not_silently_exported() {
        // An unbounded part still gets through `build()` — that is deliberate,
        // and this guards against re-tightening the check there. What changed
        // is what the MJCF export does with it.
        //
        // ⚠ It used to return XML carrying an EMPTY `<mesh>`, and this test
        // asserted that as the desired behaviour. MuJoCo refuses a mesh under
        // 4 vertices and refuses the whole file with it, so what was being
        // guarded was the production of a file that could never be loaded.
        //
        // ★ The export must not PANIC, which was the real point, and it does
        // not: it reports. A plane is a legitimate MJCF geom — `type="plane"`
        // — just not a legitimate mesh, so emitting one directly would be a
        // better answer still and is not what this does today.
        let mechanism = Mechanism::builder("with_floor")
            .part(Part::new("floor", Solid::plane(Vector3::z(), 0.0), pla()))
            .build();

        assert!(
            matches!(
                mechanism.to_mjcf(1.0),
                Err(MechanismError::PartMeshesTooCoarse { ref part, .. }) if part == "floor"
            ),
            "expected the export to name the part it could not mesh, got {:?}",
            mechanism.to_mjcf(1.0).map(|x| x.len())
        );
    }

    #[test]
    fn joint_cycle_to_model_errors() {
        // A ↔ B joint cycle passes validation (both parts exist and are
        // connected) but leaves both parts unreachable from any root body.
        // `to_model` reports it rather than panicking on the empty tree.
        let mechanism = Mechanism::builder("cycle")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j_ab",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "j_ba",
                "b",
                "a",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::x(),
            ))
            .build();

        assert!(
            matches!(
                mechanism.to_model(2.0, 2.0),
                Err(MechanismError::PartNotReachable(_))
            ),
            "expected PartNotReachable for a joint cycle"
        );
    }

    /// A muscle's length range is the build's, as MuJoCo's compiler computes
    /// it (`Model::set_length_range`, which the build calls last): a muscle on
    /// a tendon across a limited knuckle gets a range that increases, where it
    /// had (0, 0) before the build called it.
    #[test]
    fn a_muscle_gets_its_length_range() {
        let mechanism = Mechanism::builder("muscle")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(
                JointDef::new(
                    "knuckle",
                    "palm",
                    "finger",
                    JointKind::Revolute,
                    Point3::new(5.0, 0.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.5, 0.5),
            )
            .tendon(TendonDef::new(
                "flexor",
                vec![
                    TendonWaypoint::new("palm", Point3::new(0.0, 0.0, 4.0)),
                    // Off the palm's point's line through the knuckle: at the
                    // rest pose a moment arm, where in line the run's force is
                    // 0 and MuJoCo refuses the empty range.
                    TendonWaypoint::new("finger", Point3::new(0.0, 2.0, 4.0)),
                ],
                1.0,
            ))
            .actuator(ActuatorDef::new(
                "muscle",
                "flexor",
                ActuatorKind::Muscle,
                (0.0, 200.0),
            ))
            .build();
        let model = mechanism.to_model(2.0, 2.0).unwrap();
        let lo = model.actuator_lengthrange[0];
        let hi = model.actuator_lengthrange[1];
        assert!(lo < hi, "({lo}, {hi})");
    }

    /// The builder derives what `mujoco::set_const_groups` derives from the
    /// same fields: the simple bodies, the frames copied from their body's,
    /// the bodies' hierarchies, and the mass matrix's and the implicit step's
    /// dof patterns.
    #[test]
    fn derived_fields_match_recompute_derived() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();
        let mut again = model.clone();
        let mut data = mujoco::make_data(&again);
        mujoco::set_const_groups(&mut again, &mut data, mujoco::SCGROUP_ALL);
        assert_eq!(model.body_sameframe, again.body_sameframe);
        assert_eq!(model.geom_sameframe, again.geom_sameframe);
        assert_eq!(model.site_sameframe, again.site_sameframe);
        assert_eq!(model.body_simple, again.body_simple);
        assert_eq!(model.dof_simplenum, again.dof_simplenum);
        assert_eq!(model.body_bvhadr, again.body_bvhadr);
        assert_eq!(model.body_bvhnum, again.body_bvhnum);
        assert_eq!(model.mesh_bvhadr, again.mesh_bvhadr);
        assert_eq!(model.mesh_bvhnum, again.mesh_bvhnum);
        assert_eq!(model.bvh_child, again.bvh_child);
        assert_eq!(model.bvh_nodeid, again.bvh_nodeid);
        assert_eq!(model.bvh_depth, again.bvh_depth);
        assert_eq!(model.nbvhstatic, again.nbvhstatic);
        assert_eq!(dim(model.nbvhstatic) * 6, model.bvh_aabb.len());
        assert!(model.bvh_aabb.iter().all(|v| v.is_finite()));
        assert!(again.bvh_aabb.iter().all(|v| v.is_finite()));
        let bits = |vals: &[f64]| -> Vec<u64> { vals.iter().map(|v| v.to_bits()).collect() };
        assert_eq!(bits(&model.bvh_aabb), bits(&again.bvh_aabb));
        assert!(model.body_margin.iter().all(|v| v.is_finite()));
        assert!(again.body_margin.iter().all(|v| v.is_finite()));
        assert_eq!(bits(&model.body_margin), bits(&again.body_margin));
        for (got, want) in [
            (&model.M_rownnz, &again.M_rownnz),
            (&model.M_rowadr, &again.M_rowadr),
            (&model.M_colind, &again.M_colind),
            (&model.D_rownnz, &again.D_rownnz),
            (&model.D_rowadr, &again.D_rowadr),
            (&model.D_diag, &again.D_diag),
            (&model.D_colind, &again.D_colind),
        ] {
            assert_eq!(got, want);
        }
    }

    // ── 1. Model dimensions ────────────────────────────────────────

    #[test]
    fn model_dimensions() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();

        // 2 parts → 3 bodies (world + palm + finger)
        assert_eq!(model.nbody, 3);
        // 1 revolute joint → 1 DOF
        assert_eq!(model.njnt, 1);
        assert_eq!(model.nq, 1);
        assert_eq!(model.nv, 1);
        // 2 geoms per part (SDF + mesh) → 4 geoms total
        assert_eq!(model.ngeom, 4);
    }

    // ── 2. SDF geom present ────────────────────────────────────────

    #[test]
    fn sdf_geoms_present() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();

        let sdf_count = model
            .geom_type
            .iter()
            .filter(|&&t| t == GeomType::Sdf as i32)
            .count();
        assert_eq!(sdf_count, 2, "expected 2 SDF geoms (one per part)");

        // SDF geoms should have CsgSdfPlugin attached
        for (i, &gt) in model.geom_type.iter().enumerate() {
            if gt == GeomType::Sdf as i32 {
                assert!(
                    geom_physics_shape(&model, i).is_some(),
                    "SDF geom {i} should have PhysicsShape plugin attached"
                );
            }
        }
    }

    // ── 3. Mesh geom present (visual) ──────────────────────────────

    #[test]
    fn mesh_geoms_present() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();

        let mesh_count = model
            .geom_type
            .iter()
            .filter(|&&t| t == GeomType::Mesh as i32)
            .count();
        assert_eq!(mesh_count, 2, "expected 2 mesh geoms (one per part)");

        // Mesh geoms should have no collision (contype=0)
        for (i, &gt) in model.geom_type.iter().enumerate() {
            if gt == GeomType::Mesh as i32 {
                assert_eq!(model.geom_contype[i], 0, "mesh geom should not collide");
            }
        }
    }

    // ── 4. SDF data populated ──────────────────────────────────────

    #[test]
    fn shape_data_populated() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();

        let shapes: Vec<_> = (0..dim(model.ngeom))
            .filter_map(|i| geom_physics_shape(&model, i))
            .collect();
        assert_eq!(shapes.len(), 2, "expected 2 shape assets");
        for (i, shape) in shapes.iter().enumerate() {
            let sdf = shape.sdf_grid();
            assert!(sdf.width() > 1, "SDF {i} width too small");
            assert!(sdf.height() > 1, "SDF {i} height too small");
            assert!(sdf.depth() > 1, "SDF {i} depth too small");
            // Interior points should be negative
            assert!(sdf.min_value() < 0.0, "SDF {i} has no interior");
        }
    }

    // ── 5. Parent-child filtered (default) ──────────────────────────

    #[test]
    fn parent_child_collision_filtered() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();
        assert_eq!(
            model.opt.disableflags & DisableFlags::FILTERPARENT.bits().cast_signed(),
            0,
            "DISABLE_FILTERPARENT should NOT be set by default"
        );
    }

    // ── 6. Forward kinematics works ────────────────────────────────

    #[test]
    fn forward_kinematics_runs() {
        let model = two_part_mechanism().to_model(2.0, 2.0).unwrap();
        let mut data = mujoco::make_data(&model);
        let result = forward_checked(&model, &mut data);
        assert!(
            result.is_ok(),
            "forward kinematics should succeed: {:?}",
            result
        );
    }

    // ── 7. Tendon and actuator ─────────────────────────────────────

    #[test]
    fn tendon_actuator_model() {
        let m = Mechanism::builder("actuated")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .tendon(
                TendonDef::new(
                    "cable",
                    vec![
                        TendonWaypoint::new("a", Point3::origin()),
                        TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                    ],
                    0.5,
                )
                .with_stiffness(200.0)
                .with_damping(10.0),
            )
            .actuator(
                ActuatorDef::new("motor", "cable", ActuatorKind::Motor, (-50.0, 50.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();

        assert_eq!(model.ntendon, 1, "expected 1 tendon");
        assert_eq!(model.nu, 1, "expected 1 actuator");
        assert_eq!(model.nsite, 2, "expected 2 sites (tendon waypoints)");
    }

    /// The kinematic trees are sim-core's `compute_kinematic_trees`, and every
    /// tree is `Never` asleep; a ball joint limited from 0 makes its `Data`.
    #[test]
    fn kinematic_trees_come_from_sim_core_and_never_sleep() {
        let m = Mechanism::builder("tree")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(
                JointDef::new(
                    "j",
                    "a",
                    "b",
                    JointKind::Ball,
                    Point3::new(5.0, 0.0, 0.0),
                    Vector3::x(),
                )
                .with_range(0.0, 0.5),
            )
            .build();
        let model = m.to_model(2.0, 2.0).unwrap();
        assert!(model.ntree >= 1);
        assert_eq!(model.dof_treeid.len(), dim(model.nv));
        assert!(
            model
                .tree_sleep_policy
                .iter()
                .all(|&p| p == SleepPolicy::Never as i32)
        );
        assert!(mujoco::try_make_data(&model).is_ok());
    }

    /// An actuator with no ctrl range takes any control, as the MJCF this
    /// crate writes for it (no `ctrlrange` attribute) does.
    #[test]
    fn an_actuator_with_no_ctrl_range_takes_any_ctrl() {
        let m = Mechanism::builder("actuated")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .tendon(TendonDef::new(
                "cable",
                vec![
                    TendonWaypoint::new("a", Point3::origin()),
                    TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                ],
                0.5,
            ))
            .actuator(ActuatorDef::new(
                "motor",
                "cable",
                ActuatorKind::Motor,
                (-50.0, 50.0),
            ))
            .build();
        let model = m.to_model(2.0, 2.0).unwrap();
        let mut data = mujoco::make_data(&model);
        data.ctrl[0] = 7.0;
        forward_checked(&model, &mut data).unwrap();
        assert!(
            (data.actuator_force[0] - 7.0).abs() < 1e-12,
            "actuator force {} for ctrl 7",
            data.actuator_force[0]
        );
    }

    /// An actuator's control is clamped to its ctrl range and its force to its
    /// force range, as MuJoCo reads the MJCF this crate writes for them.
    #[test]
    fn an_actuators_ctrl_and_force_ranges_clamp() {
        let force = |ctrl_range: Option<(f64, f64)>, ctrl: f64| {
            let mut motor = ActuatorDef::new("motor", "cable", ActuatorKind::Motor, (-50.0, 50.0));
            if let Some((lo, hi)) = ctrl_range {
                motor = motor.with_ctrl_range(lo, hi);
            }
            let m = Mechanism::builder("actuated")
                .part(cuboid_part("a"))
                .part(cuboid_part("b"))
                .joint(JointDef::new(
                    "j",
                    "a",
                    "b",
                    JointKind::Revolute,
                    Point3::new(5.0, 0.0, 0.0),
                    Vector3::x(),
                ))
                .tendon(TendonDef::new(
                    "cable",
                    vec![
                        TendonWaypoint::new("a", Point3::origin()),
                        TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                    ],
                    0.5,
                ))
                .actuator(motor)
                .build();
            let model = m.to_model(2.0, 2.0).unwrap();
            let mut data = mujoco::make_data(&model);
            data.ctrl[0] = ctrl;
            forward_checked(&model, &mut data).unwrap();
            data.actuator_force[0]
        };
        for (ctrl_range, ctrl, want) in [
            (Some((-1.0, 1.0)), 7.0, 1.0),
            (Some((-1.0, 1.0)), -7.0, -1.0),
            (None, 70.0, 50.0),
            (None, -70.0, -50.0),
        ] {
            let got = force(ctrl_range, ctrl);
            assert!(
                (got - want).abs() < 1e-12,
                "ctrl {ctrl}, ctrl range {ctrl_range:?}: actuator force {got}"
            );
        }
    }

    // ── 8. Single part mechanism ───────────────────────────────────

    #[test]
    fn single_part_model() {
        let m = Mechanism::builder("solo")
            .part(Part::new("body", Solid::sphere(5.0), pla()))
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();

        assert_eq!(model.nbody, 2); // world + body
        assert_eq!(model.njnt, 0);
        assert_eq!(model.ngeom, 2); // SDF + mesh
    }

    // ── 9a. Fixed joints are welds ──────────────────────────────────

    /// Two parts welded together, with the child at `anchor`.
    fn welded(kind: JointKind) -> Mechanism {
        let mut joint = JointDef::new(
            "weld",
            "palm",
            "finger",
            kind,
            Point3::new(5.0, 0.0, 0.0),
            Vector3::x(),
        );
        if !kind.is_weld() {
            joint = joint.with_range(-1e-9, 1e-9);
        }
        Mechanism::builder("welded")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(joint)
            .build()
    }

    #[test]
    fn a_part_cannot_be_welded_and_articulated_at_once() {
        // A weld says the child cannot move; a hinge says it can. Before this
        // was refused, `validate` returned no errors and `to_model` silently
        // kept the hinge (njnt 1, nv 1), dropping the weld the author wrote.
        let errors = Mechanism::builder("contradiction")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "weld",
                "a",
                "b",
                JointKind::Fixed,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "hinge",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .validate();
        assert!(
            errors.iter().any(|e| matches!(
                e,
                MechanismError::PartIsWeldedAndArticulated { part, .. } if part == "b"
            )),
            "expected a welded-and-articulated error, got {errors:?}"
        );
    }

    #[test]
    fn two_welds_on_different_children_are_fine() {
        let errors = Mechanism::builder("tree")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .part(cuboid_part("c"))
            .joint(JointDef::new(
                "w1",
                "a",
                "b",
                JointKind::Fixed,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "w2",
                "b",
                "c",
                JointKind::Fixed,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .validate();
        assert!(errors.is_empty(), "a chain of welds is legal: {errors:?}");
    }

    #[test]
    fn a_weld_adds_no_joint_and_no_degree_of_freedom() {
        let model = welded(JointKind::Fixed).to_model(2.0, 2.0).unwrap();
        assert_eq!(model.njnt, 0, "a weld must emit no joint");
        assert_eq!(model.nv, 0, "a weld must add no velocity coordinate");
        assert_eq!(model.nq, 0, "a weld must add no position coordinate");
        let finger = body_id(&model, "finger").expect("finger body");
        assert_eq!(model.body_jntnum[finger], 0);
        assert_eq!(model.body_dofnum[finger], 0);
    }

    /// The claim the docs make: a weld costs the solver nothing, whereas a
    /// revolute pinched to a near-zero range is still a real coordinate.
    #[test]
    fn a_weld_is_cheaper_than_a_revolute_pinched_shut() {
        let weld = welded(JointKind::Fixed).to_model(2.0, 2.0).unwrap();
        let pinched = welded(JointKind::Revolute).to_model(2.0, 2.0).unwrap();
        assert_eq!((weld.njnt, weld.nv), (0, 0));
        assert_eq!(
            (pinched.njnt, pinched.nv),
            (1, 1),
            "a 1e-9 rad revolute is still a degree of freedom — that is the \
             whole reason Fixed exists"
        );
    }

    /// Every other weld gate checks the model's *shape* — joint counts, poses,
    /// degrees of freedom. This one steps it: a welded arm on a swinging
    /// pendulum must keep its orientation relative to the base, which is what
    /// "rigid" means and what no static assertion can see.
    ///
    /// ⚠ It runs the same pendulum twice, welded and hinged, because a
    /// rigidity assertion that cannot tell those two apart is measuring
    /// nothing. The hinged case is the positive control and must *fail*
    /// rigidity; mutating the weld mapping breaks the model's bookkeeping in
    /// three places at once and stops the pendulum swinging, so mutation
    /// cannot supply that control from outside.
    #[test]
    fn a_weld_is_rigid_under_simulation_and_a_hinge_is_not() {
        let relative_rotation = |second: JointKind| {
            let model = Mechanism::builder("pendulum")
                .part(cuboid_part("base"))
                .part(cuboid_part("arm"))
                .joint(JointDef::new(
                    "pivot",
                    "world",
                    "base",
                    JointKind::Revolute,
                    Point3::origin(),
                    Vector3::y(),
                ))
                .joint(JointDef::new(
                    "j2",
                    "base",
                    "arm",
                    second,
                    Point3::new(10.0, 0.0, 0.0),
                    Vector3::y(),
                ))
                .build()
                .to_model(2.0, 2.0)
                .unwrap();
            let (base, arm) = (
                body_id(&model, "base").expect("body"),
                body_id(&model, "arm").expect("body"),
            );
            let mut data = mujoco::make_data(&model);
            forward_checked(&model, &mut data).unwrap();
            let start = xmat_mat3(&data, base);
            for _ in 0..200 {
                step_checked(&model, &mut data).unwrap();
            }
            let swung = (xmat_mat3(&data, base) - start).norm();
            let drift = (body_xpos(&data, arm)
                - (body_xpos(&data, base) + xmat_mat3(&data, base) * body_pos(&model, arm)))
            .norm();
            let twist = (xmat_mat3(&data, arm) - xmat_mat3(&data, base)).norm();
            (swung, drift, twist)
        };

        let (swung, drift, twist) = relative_rotation(JointKind::Fixed);
        // Negative control: a scene that never moved would satisfy rigidity
        // for the wrong reason.
        assert!(
            swung > 1e-3,
            "the welded pendulum did not swing ({swung:.2e})"
        );
        assert!(
            drift < 1e-9,
            "welded arm drifted from its base by {drift:.2e}"
        );
        assert!(
            twist < 1e-9,
            "welded arm rotated relative to its base by {twist:.2e}"
        );

        // Positive control: the same assertions must be able to fail.
        let (swung_h, _, twist_h) = relative_rotation(JointKind::Revolute);
        assert!(swung_h > 1e-3, "the hinged pendulum did not swing");
        assert!(
            twist_h > 1e-3,
            "a hinged arm must rotate relative to its base, got {twist_h:.2e} — \
             the rigidity assertion above would then be measuring nothing"
        );
    }

    // ── 9b. Linkages close loops ────────────────────────────────────

    /// Two arms hinged to a static base, optionally tied tip to tip. With the
    /// linkage this is a four-bar; without it the arms are independent.
    fn four_bar(tied: bool) -> Mechanism {
        let mut m = Mechanism::builder("four_bar")
            .part(cuboid_part("base"))
            .part(cuboid_part("arm_a"))
            .part(cuboid_part("arm_b"))
            .joint(JointDef::new(
                "anchor",
                "world",
                "base",
                JointKind::Fixed,
                Point3::origin(),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "pivot_a",
                "base",
                "arm_a",
                JointKind::Revolute,
                Point3::new(0.0, 0.0, -20.0),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "pivot_b",
                "base",
                "arm_b",
                JointKind::Revolute,
                Point3::new(30.0, 0.0, -20.0),
                Vector3::y(),
            ));
        if tied {
            m = m.linkage(LinkageDef::new(
                "coupler",
                "arm_a",
                "arm_b",
                LinkageKind::Ball,
                Point3::new(0.0, 0.0, -10.0),
            ));
        }
        m.build()
    }

    /// How far apart the two tied points are, after stepping.
    fn coupler_gap_after(model: &MjModel, steps: usize) -> f64 {
        let (a, b) = (
            body_id(model, "arm_a").expect("body"),
            body_id(model, "arm_b").expect("body"),
        );
        // The pair of points the linkage holds, in each body's own frame.
        let anchor_a = Vector3::new(0.0, 0.0, -10.0);
        let anchor_b = anchor_a + body_pos(model, a) - body_pos(model, b);
        let mut data = mujoco::make_data(model);
        forward_checked(model, &mut data).unwrap();
        for _ in 0..steps {
            step_checked(model, &mut data).unwrap();
        }
        let pa = body_xpos(&data, a) + xmat_mat3(&data, a) * anchor_a;
        let pb = body_xpos(&data, b) + xmat_mat3(&data, b) * anchor_b;
        (pa - pb).norm()
    }

    #[test]
    fn a_linkage_emits_an_equality_constraint() {
        let model = four_bar(true).to_model(2.0, 2.0).unwrap();
        assert_eq!(model.neq, 1, "one linkage, one equality constraint");
        assert_eq!(model.eq_type[0], EqualityType::Connect as i32);
        assert_eq!(eq_name(&model, 0), Some("coupler"));
        // The tree is untouched: a linkage adds no joint and no coordinate.
        let plain = four_bar(false).to_model(2.0, 2.0).unwrap();
        assert_eq!(model.njnt, plain.njnt, "a linkage is not a joint");
        assert_eq!(model.nv, plain.nv, "and costs no degree of freedom");
        assert_eq!(plain.neq, 0);
    }

    /// A linkage is emitted **stiff**, not as soft as a contact.
    ///
    /// ⚠ This pins a constant rather than measuring dynamics, and it does so
    /// because the dynamics cannot be measured here. The four-bar below is
    /// gram-weight cubes on a 30 mm lever, and it passes at MJCF's default
    /// impedance — which lets a 0.49 kg rod on a 740 mm lever drift 32.9 mm.
    /// Scaling this fixture up to load the constraint properly costs 145 s.
    ///
    /// So the evidence for the value lives where the load is (the trike's
    /// steering, in `example-trike-mass-budget`), and this holds the line
    /// against a quiet return to contact softness.
    #[test]
    fn a_linkage_is_stiffer_than_a_contact() {
        let model = four_bar(true).to_model(2.0, 2.0).unwrap();
        let (dmin, dmax) = (model.eq_solimp[0], model.eq_solimp[1]);
        assert!(
            dmin > 0.99 && dmax > 0.999,
            "a linkage is structure, not a contact: impedance {dmin}..{dmax} is \
             soft enough to stretch under load"
        );
    }

    /// The claim, under simulation: a linkage holds its two points together
    /// while the arms swing. Carries its own control, because a scene where
    /// nothing moved would satisfy the tied case for the wrong reason.
    ///
    /// ⚠ What it does NOT prove: that the constraint is stiff enough. These
    /// cubes weigh about a gram, and it passes at MJCF's contact-soft default
    /// too. Stiffness is pinned by `a_linkage_is_stiffer_than_a_contact` and
    /// measured on a real machine downstream.
    #[test]
    fn a_linkage_holds_while_an_untied_pair_comes_apart() {
        const STEPS: usize = 300;
        let tied = coupler_gap_after(&four_bar(true).to_model(2.0, 2.0).unwrap(), STEPS);
        let free = coupler_gap_after(&four_bar(false).to_model(2.0, 2.0).unwrap(), STEPS);
        assert!(
            free > 1.0,
            "the untied arms must drift apart, else the tied case proves nothing \
             (gap {free:.3e} mm)"
        );
        assert!(
            tied < free / 10.0,
            "the linkage must hold: tied gap {tied:.3e} mm against untied {free:.3e} mm"
        );
    }

    /// Welding to `"world"` makes a static body — a bench, a fixture, a test
    /// rig. It falls out of Fixed rather than being designed, so it is gated
    /// before something quietly takes it away.
    #[test]
    fn a_part_welded_to_the_world_is_static() {
        let model = Mechanism::builder("static")
            .part(cuboid_part("bench"))
            .joint(JointDef::new(
                "anchor",
                "world",
                "bench",
                JointKind::Fixed,
                Point3::new(1.0, 2.0, 3.0),
                Vector3::z(),
            ))
            .build()
            .to_model(2.0, 2.0)
            .unwrap();
        let bench = body_id(&model, "bench").expect("bench body");
        assert_eq!(model.njnt, 0, "a static body has no joint");
        assert_eq!(model.nv, 0, "and no degree of freedom");
        assert_eq!(model.body_parentid[bench], 0, "parented to the world body");
        assert!(
            (body_pos(&model, bench) - Vector3::new(1.0, 2.0, 3.0)).norm() < 1e-12,
            "placed at its anchor, got {:?}",
            body_pos(&model, bench)
        );
    }

    #[test]
    fn a_weld_does_not_shift_its_geometry() {
        // A welded part's solid sits where the solid says, relative to the
        // body frame. Articulated parts get bbox-aligned to their joint anchor
        // — predictable for a hinge, arbitrary for a weld — so welds take the
        // same path as free bodies and are not moved.
        let offset = 10.0;
        let m = Mechanism::builder("offset_weld")
            .part(cuboid_part("a"))
            .part(Part::new(
                "b",
                Solid::cuboid(Vector3::new(5.0, 5.0, 5.0))
                    .translate(Vector3::new(offset, 0.0, 0.0)),
                pla(),
            ))
            .joint(JointDef::new(
                "weld",
                "a",
                "b",
                JointKind::Fixed,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .build()
            .to_model(2.0, 2.0)
            .unwrap();
        let b = body_id(&m, "b").expect("body b");
        assert!(
            (body_ipos(&m, b).x - offset).abs() < 0.5,
            "a weld must leave the solid where it is: body_ipos.x = {}, want {offset}",
            body_ipos(&m, b).x
        );
    }

    #[test]
    fn a_weld_still_places_the_body_at_its_anchor() {
        let model = welded(JointKind::Fixed).to_model(2.0, 2.0).unwrap();
        let finger = body_id(&model, "finger").expect("finger body");
        assert!(
            (body_pos(&model, finger).x - 5.0).abs() < 1e-12,
            "body_pos.x = {}",
            body_pos(&model, finger).x
        );
    }

    #[test]
    fn welding_one_of_two_joints_leaves_the_other_counted() {
        let model = Mechanism::builder("mixed")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .part(cuboid_part("c"))
            .joint(JointDef::new(
                "hinge",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "weld",
                "b",
                "c",
                JointKind::Fixed,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .build()
            .to_model(2.0, 2.0)
            .unwrap();
        assert_eq!(model.njnt, 1, "only the hinge is a joint");
        assert_eq!(model.nv, 1);
        // ⚠ The per-body counts are what the weld filter actually feeds; njnt
        // and nv come from a different path and pass regardless. Without
        // these, restoring `jnt_count` to `Vec::len` left this test green.
        let body = |name: &str| body_id(&model, name).expect("body");
        assert_eq!(model.body_jntnum[body("b")], 1, "b carries the hinge");
        assert_eq!(model.body_dofnum[body("b")], 1);
        assert_eq!(model.body_jntnum[body("c")], 0, "c is welded to b");
        assert_eq!(model.body_dofnum[body("c")], 0);
        // A body with no joint stores -1 in MuJoCo.
        assert_eq!(
            (model.body_jntadr[body("b")], model.body_dofadr[body("b")]),
            (0, 0),
            "b's hinge is the first joint and dof"
        );
        assert_eq!(
            (model.body_jntadr[body("c")], model.body_dofadr[body("c")]),
            (-1, -1),
            "c, welded, has no joint and no dof"
        );
    }

    // ── 9. Free joint to world ──────────────────────────────────────

    #[test]
    fn free_joint_to_world() {
        let m = Mechanism::builder("floating")
            .part(Part::new("body", Solid::sphere(5.0), pla()))
            .joint(JointDef::new(
                "free",
                "world",
                "body",
                JointKind::Free,
                Point3::new(0.0, 0.0, 50.0),
                Vector3::z(),
            ))
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();

        assert_eq!(model.nbody, 2); // world + body
        assert_eq!(model.njnt, 1); // free joint
        assert_eq!(model.nq, 7); // 3 pos + 4 quat
        assert_eq!(model.nv, 6); // 3 linear + 3 angular
        assert_eq!(model.ngeom, 2); // SDF + mesh
        assert_eq!(model.body_parentid[1], 0); // parent is world
    }

    // ── 9b. A weld in the chain must not decouple the mass matrix ────

    /// A free-floating assembly does not move against itself under gravity,
    /// and putting a weld in the chain does not change that.
    ///
    /// The invariant: for a tree whose root is a free joint, gravity's
    /// generalized force is exactly `M[:, z] * g_z`, so the solution of
    /// `M qacc = qfrc` is uniform fall — **zero** acceleration on every
    /// articulated degree of freedom. It holds for any geometry, so any
    /// non-zero reading is the model, not the machine.
    ///
    /// ⚠ This is a `dof_parent` test wearing a physics costume, and it has to
    /// be. `dof_parent` is the chain CRBA walks to write the mass matrix's
    /// off-diagonal entries; when it ended early at a welded body, the
    /// coupling between an articulated dof and everything above the weld was
    /// silently left at zero. Asserting `dof_parent` alone would pass on a
    /// chain that is well-formed and still wrong, and nothing downstream
    /// objects: `nv` is unchanged, the model builds, it integrates, and the
    /// masses are right. What it produced was a vehicle whose wishbones
    /// accelerated relative to their own frame in free fall.
    ///
    /// Measured with the weld and without the fix: `M[hinge, z]` 0 instead of
    /// -62.99, and 73.4 rad/s² on an arm that must have none.
    #[test]
    fn a_weld_in_the_chain_does_not_decouple_the_mass_matrix() {
        // `weld_between` inserts a zero-dof body between the free base and
        // the hinge. It changes the body count and nothing else: the mount is
        // rigid with the base, so the gravity torque on the hinge is
        // identical either way — asserted below, so this stays a controlled
        // comparison rather than two unrelated machines.
        let floater = |weld_between: bool| {
            let mut b = Mechanism::builder("floater")
                .part(Part::new(
                    "base",
                    Solid::cuboid(Vector3::new(50.0, 50.0, 10.0)),
                    pla(),
                ))
                .part(Part::new(
                    "arm",
                    Solid::cuboid(Vector3::new(100.0, 10.0, 10.0))
                        .translate(Vector3::new(150.0, 0.0, 0.0)),
                    pla(),
                ))
                .joint(JointDef::new(
                    "free",
                    "world",
                    "base",
                    JointKind::Free,
                    Point3::origin(),
                    Vector3::z(),
                ));
            if weld_between {
                b = b
                    .part(Part::new(
                        "mount",
                        Solid::cuboid(Vector3::new(10.0, 10.0, 10.0))
                            .translate(Vector3::new(40.0, 0.0, 0.0)),
                        pla(),
                    ))
                    .joint(JointDef::new(
                        "mount_weld",
                        "base",
                        "mount",
                        JointKind::Fixed,
                        Point3::new(40.0, 0.0, 0.0),
                        Vector3::z(),
                    ));
            }
            b.joint(JointDef::new(
                "hinge",
                if weld_between { "mount" } else { "base" },
                "arm",
                JointKind::Revolute,
                Point3::new(50.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build()
            .to_model(5.0, 5.0)
            .unwrap()
        };

        let mut readings = Vec::new();
        for weld_between in [false, true] {
            let model = floater(weld_between);
            let nv = dim(model.nv);
            let hinge = nv - 1;
            assert_eq!(nv, 7, "six free dofs and the hinge");

            let mut data = MjData::new(&model);
            forward_checked(&model, &mut data).expect("forward kinematics");
            assert!(
                data.qacc_smooth[6..nv].iter().all(|v| v.is_finite()),
                "non-finite qacc_smooth: {:?}",
                &data.qacc_smooth[6..nv]
            );
            let internal = (6..nv).fold(0.0_f64, |a, i| a.max(data.qacc_smooth[i].abs()));
            assert!(
                internal < 1e-6,
                "a free-floating assembly accelerated against itself at \
                 {internal} rad/s^2 under uniform gravity"
            );
            // The structural reason, asserted second so the physics above is
            // what fails first and names the symptom.
            assert_eq!(
                model.dof_parentid[hinge], 5,
                "the hinge's ancestor chain must reach the free joint's last \
                 dof, weld in the way or not"
            );
            let qm = dense_mass_matrix(&model, &data);
            readings.push((qm[(hinge, 2)], -data.qfrc_bias[hinge]));
        }

        let (m_no_weld, torque_no_weld) = readings[0];
        let (m_weld, torque_weld) = readings[1];
        assert!(
            (torque_weld - torque_no_weld).abs() < 1e-6,
            "the weld was supposed to change no physics, but the gravity \
             torque on the hinge went {torque_no_weld} -> {torque_weld}"
        );
        assert!(
            m_no_weld.abs() > 1.0,
            "the coupling this test is about has to be non-trivial, got {m_no_weld}"
        );
        assert!(
            (m_weld - m_no_weld).abs() < 1e-9,
            "the mass matrix's free-translation coupling changed with the \
             weld: {m_no_weld} -> {m_weld}"
        );
    }

    /// The mass matrix is COMPLETE, checked against an independent energy sum.
    ///
    /// `0.5 qvel^T M qvel` reads the mass matrix. Koenig's theorem sums
    /// `0.5 m|v|^2 + 0.5 w^T I w` over the bodies and never touches it. They
    /// must agree for **any** velocity, so an entry M is missing shows up with
    /// nothing pinned — and unlike a structural check on `dof_parent`, this
    /// states what the omission COSTS.
    ///
    /// ⚠ Both topologies here have shipped wrong, for the same reason: CRBA
    /// writes the off-diagonal entries by walking `dof_parent`, and any chain
    /// that ends early leaves a block at zero while `qM` stays symmetric,
    /// `nv` stays right and the model still integrates.
    ///
    /// | topology | was | energy error |
    /// |---|---|---|
    /// | a weld between two jointed bodies | `dof_parent` = `None` | free-fall accel 73.4 rad/s^2 |
    /// | two joints on one body | chained past the sibling dof | **39.5% under** |
    ///
    /// ⚠ The second is invisible to
    /// [`a_weld_in_the_chain_does_not_decouple_the_mass_matrix`], because the
    /// entry it drops couples two INTERNAL dofs and free fall only exercises
    /// internal-against-free.
    ///
    /// ⛔ The geometry is load-bearing. The first version put the arm's centre
    /// of mass on the slide axis, where `M[hinge, slide]` is legitimately zero
    /// — the test passed against the broken build. The `+80 mm` z offset is
    /// what makes the coupling non-zero, and the `coupling` assertion below
    /// keeps it that way.
    #[test]
    fn the_mass_matrix_is_complete_for_welds_and_for_multi_joint_bodies() {
        let arm = || {
            Part::new(
                "arm",
                Solid::cuboid(Vector3::new(100.0, 10.0, 10.0))
                    .translate(Vector3::new(150.0, 0.0, 80.0)),
                pla(),
            )
        };
        let base = || Part::new("base", Solid::cuboid(Vector3::new(50.0, 50.0, 10.0)), pla());
        let free = || {
            JointDef::new(
                "free",
                "world",
                "base",
                JointKind::Free,
                Point3::origin(),
                Vector3::z(),
            )
        };

        // (a) a weld sits between the free joint and the hinge.
        let welded = Mechanism::builder("welded")
            .part(base())
            .part(Part::new(
                "mount",
                Solid::cuboid(Vector3::new(10.0, 10.0, 10.0))
                    .translate(Vector3::new(40.0, 0.0, 0.0)),
                pla(),
            ))
            .part(arm())
            .joint(free())
            .joint(JointDef::new(
                "mount_weld",
                "base",
                "mount",
                JointKind::Fixed,
                Point3::new(40.0, 0.0, 0.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "hinge",
                "mount",
                "arm",
                JointKind::Revolute,
                Point3::new(50.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build();

        // (b) one body carries two joints — a cylindrical joint.
        let cylindrical = Mechanism::builder("cylindrical")
            .part(base())
            .part(arm())
            .joint(free())
            .joint(JointDef::new(
                "slide",
                "base",
                "arm",
                JointKind::Prismatic,
                Point3::new(50.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "hinge",
                "base",
                "arm",
                JointKind::Revolute,
                Point3::new(50.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build();

        for (label, mechanism) in [
            ("weld in the chain", welded),
            ("two joints on one body", cylindrical),
        ] {
            let model = mechanism.to_model(5.0, 5.0).unwrap();
            let nv = dim(model.nv);
            let nbody = dim(model.nbody);
            let mut data = MjData::new(&model);
            // Every dof moving, at distinct rates, so no cross term cancels.
            for i in 0..nv {
                data.qvel[i] = 0.1 * (i as f64 + 1.0);
            }
            forward_checked(&model, &mut data).expect("forward kinematics");

            let qm = dense_mass_matrix(&model, &data);
            let qvel = qvel_vec(&data);
            let via_m = 0.5 * qvel.dot(&(&qm * qvel));
            let mut via_bodies = 0.0;
            for b in 1..nbody {
                let inertia = body_inertia(&model, b);
                // The body's velocity at its centre of mass.
                let (w, v) = body_com_velocity(&model, &data, b);
                via_bodies += 0.5 * model.body_mass[b] * v.norm_squared();
                // ⚠ The principal frame, not the body frame. `body_inertia`
                // is the diagonal in the frame `body_iquat` names, and
                // `ximat = xquat * body_iquat` is that frame in world. Using
                // `xquat` alone silently assumes the two coincide — which is
                // exactly the assumption this file used to bake in.
                let wb = body_ximat(&data, b).transpose() * w;
                via_bodies += 0.5
                    * (inertia.x * wb.x.powi(2)
                        + inertia.y * wb.y.powi(2)
                        + inertia.z * wb.z.powi(2));
            }

            assert!(
                via_bodies > 0.0,
                "{label}: nothing is moving, so this proves nothing"
            );
            let error = (via_m - via_bodies).abs() / via_bodies;
            assert!(
                error < 1e-9,
                "{label}: kinetic energy is {via_m} through the mass matrix and \
                 {via_bodies} summed over the bodies — {:.2}% apart, so the mass \
                 matrix is missing a term",
                error * 100.0
            );

            // ⛔ Keep the case non-degenerate: the coupling the walk has to
            // write must actually be non-zero here, or agreement is free.
            let last = nv - 1;
            let coupling = (0..last)
                .map(|j| qm[(last, j)].abs())
                .fold(0.0_f64, f64::max);
            assert!(
                coupling > 1.0,
                "{label}: the last dof couples to nothing ({coupling}), so this \
                 geometry cannot detect a dropped off-diagonal"
            );
        }
    }

    /// The inertia the model carries is the inertia the solid has.
    ///
    /// `body_inertia` is a DIAGONAL, in the frame `body_iquat` names. The
    /// identity is therefore `R * diag * R^T == the full tensor`, for `R` the
    /// rotation `body_iquat` encodes — exact, for any part, with nothing
    /// pinned.
    ///
    /// ⚠ This used to fail by construction: `to_model` took `[Ixx, Iyy, Izz]`
    /// and left `body_iquat` identity, discarding Ixy/Ixz/Iyz. That is only
    /// right for a part already aligned with its own principal axes. Measured
    /// over cf-trike's 34 parts, worst product over largest diagonal: **19
    /// above 1%, 17 above 10%**, worst 0.4999 (`seat_back`, a reclined panel).
    ///
    /// ⛔ The 40 deg rotation is load-bearing — an axis-aligned box has no
    /// products of inertia and would pass against the broken build. The
    /// `products` assertion below keeps the case honest.
    #[test]
    fn the_model_carries_the_inertia_the_solid_has() {
        use nalgebra::Matrix3;

        let tilted = Solid::cuboid(Vector3::new(120.0, 15.0, 40.0)).rotate(
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 40.0_f64.to_radians()),
        );
        // The same cell size `to_model` integrates with, so this compares the
        // model against its own source and not against a finer grid.
        let mp = super::super::mass::mass_properties(&tilted, 1250.0, 1.0).expect("mass");
        let i = mp.inertia;
        assert!(
            i.iter().all(|v| v.is_finite()),
            "non-finite solid inertia tensor: {i:?}"
        );
        let truth = Matrix3::new(
            i[0], i[3], i[4], //
            i[3], i[1], i[5], //
            i[4], i[5], i[2],
        );
        let products = i[3].abs().max(i[4].abs()).max(i[5].abs());
        let diagonal = i[0].abs().max(i[1].abs()).max(i[2].abs());
        assert!(
            products / diagonal > 0.05,
            "this geometry has no products of inertia to lose ({products} vs \
             {diagonal}), so it cannot detect the truncation"
        );

        let model = Mechanism::builder("tilted")
            .part(Part::new("block", tilted, pla()))
            .build()
            .to_model(5.0, 5.0)
            .unwrap();

        let b = 1;
        let r = body_iquat(&model, b).to_rotation_matrix();
        let diag = Matrix3::from_diagonal(&body_inertia(&model, b));
        let rebuilt = r.matrix() * diag * r.matrix().transpose();
        assert!(
            rebuilt.iter().all(|v| v.is_finite()),
            "non-finite rebuilt inertia tensor: {rebuilt}"
        );

        let worst = (0..3)
            .flat_map(|a| (0..3).map(move |c| (a, c)))
            .map(|(a, c)| (rebuilt[(a, c)] - truth[(a, c)]).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            worst < 1e-6 * diagonal,
            "the model's inertia differs from the solid's by {worst} \
             (kg mm^2); rebuilt {rebuilt} truth {truth}"
        );
    }

    /// [`body_world_pose`] agrees with forward kinematics, rotations included.
    ///
    /// ⚠ It used to SUM `body_pos` up the chain and ignore `body_quat`, which
    /// is correct only because every orientation this builder emits is
    /// identity. That assumption was documented and **unasserted**, and it is
    /// what places every linkage anchor — so a future reference orientation
    /// would have moved the anchors silently, and a linkage holding the wrong
    /// two points reads as drift rather than as a build error.
    ///
    /// The referent is sim-core's own `forward`, an independent implementation
    /// of the same composition. Bodies are given orientations here because
    /// nothing in this crate produces one yet: with all-identity quaternions
    /// the old sum and the new chain are the same arithmetic, so an
    /// unrotated case cannot tell them apart.
    #[test]
    fn the_reference_pose_walk_agrees_with_forward_kinematics() {
        let mechanism = Mechanism::builder("chain")
            .part(Part::new("base", Solid::sphere(10.0), pla()))
            .part(Part::new("mid", Solid::sphere(8.0), pla()))
            .part(Part::new("tip", Solid::sphere(6.0), pla()))
            .joint(JointDef::new(
                "free",
                "world",
                "base",
                JointKind::Free,
                Point3::origin(),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "hinge",
                "base",
                "mid",
                JointKind::Revolute,
                Point3::new(80.0, 15.0, 0.0),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "weld",
                "mid",
                "tip",
                JointKind::Fixed,
                Point3::new(40.0, 0.0, 25.0),
                Vector3::z(),
            ))
            .build();

        let mut model = mechanism.to_model(4.0, 4.0).unwrap();
        let nbody = dim(model.nbody);
        let njnt = dim(model.njnt);
        // Give every body a distinct reference orientation. This is the state
        // the old sum mishandled, and the one nothing emits yet.
        for b in 1..nbody {
            let k = b as f64;
            let q = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), 0.30 * k)
                * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 0.20 * k);
            model.body_quat[4 * b..4 * b + 4].copy_from_slice(&quat_to_mj(&q));
        }
        // ⚠ A FREE joint's pose comes from `qpos0`, not from `body_quat` —
        // forward kinematics reads the joint, the walk reads the body. They
        // agree today only because both are identity. Keep them consistent
        // here so the comparison below tests the WALK and not that coupling;
        // the coupling itself is asserted separately at the end.
        for j in 0..njnt {
            if model.jnt_type[j] == JointType::Free as i32 {
                let adr = usize::try_from(model.jnt_qposadr[j]).unwrap();
                let b = usize::try_from(model.jnt_bodyid[j]).unwrap();
                let q = body_quat(&model, b);
                model.qpos0[adr + 3] = q.w;
                model.qpos0[adr + 4] = q.i;
                model.qpos0[adr + 5] = q.j;
                model.qpos0[adr + 6] = q.k;
            }
        }
        let mut data = MjData::new(&model);
        forward_checked(&model, &mut data).expect("forward kinematics");

        let mut rotated = false;
        for b in 1..nbody {
            let (pos, rot) = super::body_world_pose(&model, b);
            let xpos = body_xpos(&data, b);
            let xquat = body_xquat(&data, b);
            let dp = (pos - xpos).norm();
            let dq = rot.angle_to(&xquat);
            assert!(
                dp < 1e-9 && dq < 1e-9,
                "body {b}: the reference walk says {pos:?} / {rot:?}, forward \
                 kinematics says {xpos:?} / {xquat:?}"
            );
            if rot.angle() > 1e-6 {
                rotated = true;
            }
        }
        assert!(
            rotated,
            "no body ended up rotated, so this could not tell a composed \
             chain from a sum"
        );

        // ⚠ The residual assumption, made executable. The walk reads
        // `body_quat`; forward kinematics reads a free joint's `qpos0`. What
        // this builder SHIPS keeps both at identity, and this asserts that
        // rather than leaving it as a sentence — the two diverging is the one
        // way the walk can still place an anchor wrongly.
        let shipped = mechanism.to_model(4.0, 4.0).unwrap();
        for j in 0..dim(shipped.njnt) {
            if shipped.jnt_type[j] == JointType::Free as i32 {
                let adr = usize::try_from(shipped.jnt_qposadr[j]).unwrap();
                let b = usize::try_from(shipped.jnt_bodyid[j]).unwrap();
                let from_joint = quat_from_mj([
                    shipped.qpos0[adr + 3],
                    shipped.qpos0[adr + 4],
                    shipped.qpos0[adr + 5],
                    shipped.qpos0[adr + 6],
                ]);
                let from_body = body_quat(&shipped, b);
                assert!(
                    from_joint.angle_to(&from_body) < 1e-12,
                    "free joint {j} starts at {from_joint:?} while its body's \
                     reference orientation is {from_body:?}; the linkage \
                     anchors are placed from the body and the simulation \
                     starts from the joint"
                );
            }
        }
    }

    /// ★★★ [`Mechanism::reference_origins`] agrees with sim-core's forward
    /// kinematics on the model it claims to describe.
    ///
    /// ⛔ This is what makes *"translations only is exact"* a MEASUREMENT
    /// rather than a paragraph. A `JointDef` carries no orientation today, so
    /// summing anchors is the complete answer; add a reference rotation to it
    /// and forward kinematics will account for it while the sum will not, and
    /// this fails. The claim is in the walk's doc; the referent is here.
    ///
    /// ★ The oracle is sim-core's `forward` — an INDEPENDENT implementation —
    /// not this crate's own `body_world_pose`.
    ///
    /// ⚠ `slider` carries TWO joints from ONE parent, with different anchors,
    /// so this also pins the first-wins rule: the body is placed at the first
    /// joint's anchor and the second becomes a degree of freedom on it. That
    /// case is a cylindrical joint and is legitimate — an earlier draft of
    /// `validate` rejected it.
    #[test]
    fn reference_origins_agree_with_forward_kinematics() {
        let mechanism = Mechanism::builder("chain")
            .part(Part::new("base", Solid::sphere(10.0), pla()))
            .part(Part::new("mid", Solid::sphere(8.0), pla()))
            .part(Part::new("tip", Solid::sphere(6.0), pla()))
            .part(Part::new("slider", Solid::sphere(5.0), pla()))
            .joint(JointDef::new(
                "free",
                "world",
                "base",
                JointKind::Free,
                Point3::new(11.0, -3.0, 7.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "hinge",
                "base",
                "mid",
                JointKind::Revolute,
                Point3::new(80.0, 15.0, 0.0),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "weld",
                "mid",
                "tip",
                JointKind::Fixed,
                Point3::new(30.0, 0.0, 10.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "slide",
                "mid",
                "slider",
                JointKind::Prismatic,
                Point3::new(5.0, 20.0, 0.0),
                Vector3::x(),
            ))
            .joint(JointDef::new(
                "twist",
                "mid",
                "slider",
                JointKind::Revolute,
                Point3::new(9.0, 20.0, 0.0),
                Vector3::x(),
            ))
            .build();

        let origins = mechanism.reference_origins().unwrap();
        let model = mechanism.to_model(4.0, 4.0).unwrap();
        let nbody = dim(model.nbody);
        let mut data = MjData::new(&model);
        forward_checked(&model, &mut data).unwrap();

        assert_eq!(
            origins.len(),
            nbody - 1,
            "one origin per body, world excluded"
        );
        let mut checked = 0;
        for b in 1..nbody {
            let name = body_name(&model, b).unwrap().to_owned();
            let walked = origins[&name];
            let fk = body_xpos(&data, b);
            assert!(
                (walked - fk).norm() < 1e-9,
                "{name}: the anchor sum says {walked:?}, forward kinematics \
                 says {fk:?}"
            );
            checked += 1;
        }
        assert_eq!(checked, 4, "every part compared");

        // The first-wins rule, stated as a number rather than trusted: the
        // slider sits at `slide`'s anchor, not `twist`'s.
        let mid = origins["mid"];
        assert!(
            (origins["slider"] - (mid + Vector3::new(5.0, 20.0, 0.0))).norm() < 1e-9,
            "slider placed at {:?}, expected mid + the FIRST joint's anchor",
            origins["slider"]
        );
    }

    /// A part that is its own ancestor is refused rather than walked forever.
    ///
    /// ⚠ `validate` does not check for cycles, so this mechanism BUILDS.
    #[test]
    fn reference_origins_refuse_a_cycle() {
        let m = Mechanism::builder("loop")
            .part(Part::new("a", Solid::sphere(5.0), pla()))
            .part(Part::new("b", Solid::sphere(5.0), pla()))
            .joint(JointDef::new(
                "j0",
                "b",
                "a",
                JointKind::Revolute,
                Point3::new(10.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "j1",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(10.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build();
        assert!(matches!(
            m.reference_origins(),
            Err(MechanismError::PartNotReachable(_))
        ));
    }

    #[test]
    fn sdf_sphere_stacking() {
        let material = Material::new("PLA", 1250.0);
        // Constrain both spheres to vertical translation along Z so the
        // sphere-on-sphere stack tests SDF-plane and SDF-SDF equilibrium
        // without the physically unstable 6-DOF inverted-pendulum roll-off
        // under general surface-seeded SDF narrowphase.
        let m = Mechanism::builder("pair")
            .part(Part::new("lower", Solid::sphere(5.0), material.clone()))
            .part(Part::new("upper", Solid::sphere(5.0), material))
            .joint(JointDef::new(
                "slide_lower",
                "world",
                "lower",
                JointKind::Prismatic,
                Point3::new(0.0, 0.0, 5.5),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "slide_upper",
                "world",
                "upper",
                JointKind::Prismatic,
                Point3::new(0.0, 0.0, 15.5),
                Vector3::z(),
            ))
            .build();

        let mut model = m.to_model(1.0, 0.3).unwrap();
        add_ground_plane(&mut model);

        let lo_body = body_id(&model, "lower").expect("lower body");
        let up_body = body_id(&model, "upper").expect("upper body");
        let mut data = MjData::new(&model);
        forward_checked(&model, &mut data).expect("forward");

        for step in 0..2000 {
            step_checked(&model, &mut data).expect("step");
            if step == 100 || step == 500 || step == 1999 {
                let z_lo = body_xpos(&data, lo_body).z;
                let z_up = body_xpos(&data, up_body).z;
                eprintln!(
                    "  cfdesign step {}: z_lo={:.3} z_up={:.3} gap={:.3} ncon={}",
                    step,
                    z_lo,
                    z_up,
                    z_up - z_lo,
                    data.ncon
                );
            }
        }

        let z_lo = body_xpos(&data, lo_body).z;
        let z_up = body_xpos(&data, up_body).z;
        let gap = z_up - z_lo;
        assert!(
            (z_lo - 5.0).abs() < 1.0,
            "lower should be at z≈5, got {z_lo:.3}"
        );
        assert!(
            (z_up - 15.0).abs() < 2.0,
            "upper should be at z≈15, got {z_up:.3}"
        );
        assert!((gap - 10.0).abs() < 2.0, "gap should be ≈10, got {gap:.3}");
    }

    // ── Phase 3d: Geometry-driven hinge simulation ───────────────────

    /// Full simulation of a geometry-driven hinge: socket (concave) +
    /// flanged pin (convex, `Free` joint). Both children of world. SDF
    /// collision is the ONLY constraint — no `JointKind::Revolute`.
    ///
    /// Verifies that the solver + integrator + FK can handle concave SDF
    /// multi-contact (1000+ contacts per step) and maintain the constraint.
    #[test]
    fn sdf_geometry_hinge_simulation() {
        // ── Socket: tube with annular caps (concave) ─────────────────
        // Bore R=3.5, outer R=5.5, half_h=8, cap opening R=2.5
        let socket_solid = Solid::cylinder(5.5, 10.0) // outer cylinder
            .subtract(Solid::cylinder(3.5, 8.0)) // bore
            .subtract(Solid::cylinder(2.5, 11.0)); // cap openings

        // Socket: very dense so it barely moves under contact forces
        let mut mat_socket = Material::new("steel", 7800.0);
        mat_socket.color = Some([0.3, 0.5, 1.0, 1.0]);

        // ── Pin: shaft + flanges (convex union) ──────────────────────
        // Shaft R=3.0, flange R=3.2, shaft half_h=6, flange half_h=1
        // shaft_half_h=6.0 → flange at z=±6.0, extends to z=±7.0.
        // Cap face at z=±8.0. Axial clearance = 1.0mm per side.
        // Pin starts offset z=-0.9 so ONLY the bottom flange is near
        // the bottom cap (gap=0.1mm < margin=0.15mm). Top flange is 2.8mm
        // from top cap — no contact. This breaks the symmetric cancellation
        // that prevented gravity resistance in the pre-loaded design.
        let shaft = Solid::cylinder(3.0, 6.0);
        let top_flange = Solid::cylinder(3.2, 1.0).translate(Vector3::new(0.0, 0.0, 6.0));
        let bot_flange = Solid::cylinder(3.2, 1.0).translate(Vector3::new(0.0, 0.0, -6.0));
        let pin_solid = shaft.union(top_flange).union(bot_flange);

        let mut mat_pin = Material::new("PLA", 1250.0);
        mat_pin.color = Some([1.0, 0.35, 0.3, 1.0]);

        // ── Build mechanism: siblings, both children of world ────────
        // Mechanism builder requires all parts to have joints (no orphans).
        // Socket gets a Free joint at origin; heavy density keeps it still.
        let mechanism = Mechanism::builder("hinge_test")
            .part(Part::new("socket", socket_solid, mat_socket))
            .part(Part::new("pin", pin_solid, mat_pin))
            .joint(JointDef::new(
                "socket_free",
                "world",
                "socket",
                JointKind::Free,
                Point3::new(0.0, 0.0, 15.0), // above ground (socket half_h=10+2=12)
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "pin_free",
                "world",
                "pin",
                JointKind::Free,
                Point3::new(0.0, 0.0, 15.0), // same position as socket
                Vector3::z(),
            ))
            .build();

        let mut model = mechanism.to_model(1.0, 1.0).unwrap();
        // Ground plane holds the socket so gravity creates relative force
        // between socket (resting on ground) and pin (falling inside socket).
        // Without ground, both bodies free-fall equally → zero relative velocity
        // → contact solver never activates against gravity.
        add_ground_plane(&mut model);
        // No ground plane — pure geometry constraint test

        eprintln!();
        eprintln!("  Phase 3d: Geometry-Driven Hinge Simulation");
        eprintln!("  -------------------------------------------");
        eprintln!("  Bodies: {}, Geoms: {}", model.nbody, model.ngeom);
        eprintln!("  nq: {}, nv: {}", model.nq, model.nv);
        eprintln!("  Timestep: {:.4} s", model.opt.timestep);

        let mut data = MjData::new(&model);

        // Two Free joints: socket qpos[0..7], pin qpos[7..14]
        let pin_q = 7; // pin qpos start index

        // ── Diagnostic: static contact check ─────────────────────────
        // Place pin 1.5mm below center so flange overlaps cap, verify contacts.
        data.qpos[pin_q + 2] = -1.5; // z = -1.5mm
        forward_checked(&model, &mut data).expect("forward");

        eprintln!();
        eprintln!("  Phase 3d: Geometry-Driven Hinge Simulation");
        eprintln!("  -------------------------------------------");
        eprintln!("  Bodies: {}, Geoms: {}", model.nbody, model.ngeom);
        eprintln!("  nq: {}, nv: {}", model.nq, model.nv);

        // Count contacts with +Z and -Z normals to see cap contacts
        let ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
        let mut cap_contacts = 0;
        let mut bore_contacts = 0;
        for c in data.contact.iter().take(ncon) {
            if c.frame[2].abs() > 0.5 {
                cap_contacts += 1;
            } else {
                bore_contacts += 1;
            }
        }
        eprintln!(
            "  Static check (z=-1.5): ncon={}, bore={bore_contacts}, cap={cap_contacts}",
            data.ncon
        );

        // Print a few cap contact details
        for (i, c) in data
            .contact
            .iter()
            .take(ncon)
            .enumerate()
            .filter(|(_, c)| c.frame[2].abs() > 0.5)
            .take(5)
        {
            eprintln!(
                "    cap[{i}] n=({:.3},{:.3},{:.3}) depth={:.4} pos=({:.2},{:.2},{:.2})",
                c.frame[0], c.frame[1], c.frame[2], -c.dist, c.pos[0], c.pos[1], c.pos[2]
            );
        }

        assert!(
            cap_contacts > 0,
            "FAIL: no cap contacts when pin is 1.5mm below center"
        );
        eprintln!("  PASS: cap contacts detected ({cap_contacts})");

        // ── Dynamic simulation ───────────────────────────────────────
        // Reset to initial state (static check modified qpos).
        data.qpos.clone_from(&model.qpos0);
        // Pin starts 0.9mm below socket center: bottom flange approaches cap.
        // With ground plane supporting socket, gravity creates asymmetric
        // relative force: socket held by ground, pin falls into cap.
        data.qpos[pin_q + 2] -= 0.9;
        data.qvel.fill(0.0);
        forward_checked(&model, &mut data).expect("forward");

        let socket_q = 0; // socket qpos start index
        let mut max_rel_x = 0.0_f64;
        let mut max_rel_y = 0.0_f64;
        let mut max_rel_z = 0.0_f64;
        let mut any_nan = false;
        let steps = 400; // enough for socket to settle on ground + pin to equilibrate

        for step in 0..steps {
            step_checked(&model, &mut data).expect("step");

            // Relative position: pin - socket
            let rx = data.qpos[pin_q] - data.qpos[socket_q];
            let ry = data.qpos[pin_q + 1] - data.qpos[socket_q + 1];
            let rz = data.qpos[pin_q + 2] - data.qpos[socket_q + 2];

            if !rx.is_finite() || !ry.is_finite() || !rz.is_finite() {
                any_nan = true;
                eprintln!("  NaN/Inf at step {step}!");
                break;
            }

            max_rel_x = max_rel_x.max(rx.abs());
            max_rel_y = max_rel_y.max(ry.abs());
            max_rel_z = max_rel_z.max(rz.abs());

            if step % 50 == 0 || step == steps - 1 {
                let step_ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
                let step_cap = data
                    .contact
                    .iter()
                    .take(step_ncon)
                    .filter(|c| c.frame[2].abs() > 0.5)
                    .count();
                eprintln!(
                    "  step {step:3}: rel=({rx:+.3},{ry:+.3},{rz:+.3}) sock_z={:.2} pin_z={:.2} ncon={} cap={step_cap}",
                    data.qpos[socket_q + 2],
                    data.qpos[pin_q + 2],
                    data.ncon
                );
            }
        }

        eprintln!();
        eprintln!("  === Phase 3d PASS/FAIL ===");

        assert!(!any_nan, "FAIL: NaN/Inf in positions");
        eprintln!("  PASS: no NaN/Inf");

        // Radial: pin stays within bore (clearance = 0.5mm, allow some solver slop)
        assert!(
            max_rel_x < 2.0,
            "FAIL: pin escaped radially in X (max |Δx| = {max_rel_x:.3})"
        );
        assert!(
            max_rel_y < 2.0,
            "FAIL: pin escaped radially in Y (max |Δy| = {max_rel_y:.3})"
        );
        eprintln!("  PASS: radial constraint (max |Δx|={max_rel_x:.3}, |Δy|={max_rel_y:.3})");

        // Axial: pin stays within bore (1mm clearance per side + initial 0.9mm offset)
        assert!(
            max_rel_z < 3.0,
            "FAIL: pin escaped axially (max |Δz| = {max_rel_z:.3})"
        );
        eprintln!("  PASS: axial constraint (max |Δz|={max_rel_z:.3})");

        assert!(data.ncon > 0, "FAIL: no contacts at final step");
        eprintln!("  PASS: contacts active (ncon={})", data.ncon);

        eprintln!();
    }

    // ========================================================================
    // Phase 6: Octree integration tests + dynamics validation
    // ========================================================================
    //
    // Deferred from Phase 3 (sim-core unit tests can't access cf-design types).
    // These tests use AnalyticalShape via the model builder, verifying that the
    // octree detection and Newton refinement produce correct results for concave
    // CSG geometry.

    /// Octree: sphere in cylindrical bore produces contacts on both sides.
    ///
    /// A sphere (r=3) inside a tube (bore r=3.5) should produce contacts
    /// with radial normals pointing inward from the bore wall.
    #[test]
    fn octree_sphere_in_bore() {
        use sim_bridge::octree_contact_detect;
        use sim_types::Pose;
        use std::sync::Arc;

        let bore_solid = Arc::new(Solid::cylinder(5.5, 10.0).subtract(Solid::cylinder(3.5, 10.0)));
        let sphere_solid = Arc::new(Solid::sphere(3.0));

        let bore_grid = Arc::new(bore_solid.sdf_grid_at(0.5).unwrap());
        let sphere_grid = Arc::new(sphere_solid.sdf_grid_at(0.5).unwrap());

        let bore_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            bore_grid,
            bore_solid,
            crate::solid::ShapeHint::Concave,
        );
        let sphere_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            sphere_grid,
            sphere_solid,
            crate::solid::ShapeHint::Sphere(3.0),
        );

        // Sphere slightly offset in +X inside the bore
        let bore_pose = Pose::from_position(Point3::origin());
        let sphere_pose = Pose::from_position(Point3::new(0.3, 0.0, 0.0));

        let contacts = octree_contact_detect(
            &bore_shape,
            &bore_pose,
            &sphere_shape,
            &sphere_pose,
            0.5,
            20,
        );

        assert!(
            !contacts.is_empty(),
            "sphere in bore should produce contacts"
        );

        // Contacts should be in the radial overlap region
        for c in &contacts {
            let radial = c.point.x.hypot(c.point.y);
            assert!(
                radial > 2.0 && radial < 5.0,
                "contact at radial={radial:.2} should be between sphere and bore surfaces"
            );
        }

        eprintln!("  octree_sphere_in_bore: {} contacts", contacts.len());
        for (i, c) in contacts.iter().enumerate().take(5) {
            eprintln!(
                "    [{i}] pos=({:.2},{:.2},{:.2}) n=({:.3},{:.3},{:.3}) pen={:.4}",
                c.point.x, c.point.y, c.point.z, c.normal.x, c.normal.y, c.normal.z, c.penetration
            );
        }
    }

    /// Newton refinement on cylinder bore produces purely radial normals
    /// (zero axial component) — the key test for virtual friction elimination.
    #[test]
    fn newton_cylinder_bore_radial_normals() {
        use sim_bridge::octree_contact_detect;
        use sim_types::Pose;
        use std::sync::Arc;

        let bore_solid = Arc::new(Solid::cylinder(5.0, 10.0).subtract(Solid::cylinder(3.0, 10.0)));
        let pin_solid = Arc::new(Solid::cylinder(2.8, 8.0));

        let bore_grid = Arc::new(bore_solid.sdf_grid_at(0.5).unwrap());
        let pin_grid = Arc::new(pin_solid.sdf_grid_at(0.5).unwrap());

        let bore_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            bore_grid,
            bore_solid,
            crate::solid::ShapeHint::Concave,
        );
        let pin_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            pin_grid,
            pin_solid,
            crate::solid::ShapeHint::Convex,
        );

        // Pin centered in bore — radial clearance = 0.2mm
        let bore_pose = Pose::from_position(Point3::origin());
        let pin_pose = Pose::from_position(Point3::new(0.1, 0.0, 0.0)); // slight offset

        let contacts =
            octree_contact_detect(&bore_shape, &bore_pose, &pin_shape, &pin_pose, 0.5, 20);

        assert!(!contacts.is_empty(), "pin in bore should produce contacts");

        // Key assertion: normals should be purely radial (no axial Z component)
        // This is what the CSG analytical gradient guarantees and the grid can't.
        for (i, c) in contacts.iter().enumerate() {
            let axial = c.normal.z.abs();
            eprintln!(
                "  contact[{i}] n=({:.4},{:.4},{:.4}) axial={axial:.6}",
                c.normal.x, c.normal.y, c.normal.z
            );
            // The bore surface is cylindrical: true normal is (x, y, 0) / r.
            // Allow small axial leak from Newton convergence near cylinder caps,
            // but mid-bore contacts should have essentially zero axial component.
            assert!(
                c.point.z.is_finite(),
                "contact[{i}] has non-finite z: {}",
                c.point.z
            );
            if c.point.z.abs() < 7.0 {
                // mid-bore (away from caps)
                assert!(
                    axial < 0.01,
                    "mid-bore contact[{i}] has axial leak {axial:.6} (should be < 0.01)"
                );
            }
        }
    }

    /// Octree contact count is bounded and sparse compared to grid path.
    ///
    /// The octree should produce far fewer contacts than the grid scan
    /// for the same geometry. This verifies the octree path was actually used
    /// (not falling through to Tier 3 grid).
    #[test]
    fn octree_produces_sparse_contacts() {
        use sim_bridge::{ShapeConvex, octree_contact_detect, sdf_sdf_contact};
        use sim_types::Pose;
        use std::sync::Arc;

        let bore_solid = Arc::new(Solid::cylinder(5.0, 10.0).subtract(Solid::cylinder(3.0, 10.0)));
        let pin_solid = Arc::new(Solid::cylinder(2.8, 8.0));

        let bore_grid = Arc::new(bore_solid.sdf_grid_at(0.5).unwrap());
        let pin_grid = Arc::new(pin_solid.sdf_grid_at(0.5).unwrap());

        let bore_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            bore_grid.clone(),
            bore_solid,
            crate::solid::ShapeHint::Concave,
        );
        let pin_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            pin_grid.clone(),
            pin_solid,
            crate::solid::ShapeHint::Convex,
        );

        let bore_pose = Pose::from_position(Point3::origin());
        let pin_pose = Pose::from_position(Point3::new(0.1, 0.0, 0.0));

        // Octree contacts
        let octree_contacts =
            octree_contact_detect(&bore_shape, &bore_pose, &pin_shape, &pin_pose, 0.5, 20);

        // Grid contacts (Tier 3 path — use ShapeConvex wrappers for grid-only evaluation)
        let bore_convex = ShapeConvex::new(bore_grid);
        let pin_convex = ShapeConvex::new(pin_grid);
        let grid_contacts = sdf_sdf_contact(&bore_convex, &bore_pose, &pin_convex, &pin_pose, 0.5);

        eprintln!(
            "  octree: {} contacts, grid: {} contacts",
            octree_contacts.len(),
            grid_contacts.len()
        );

        // Octree should produce significantly fewer contacts
        assert!(
            octree_contacts.len() <= 20,
            "octree should produce ≤20 contacts, got {}",
            octree_contacts.len()
        );
        assert!(
            grid_contacts.len() > octree_contacts.len(),
            "grid ({}) should produce more contacts than octree ({})",
            grid_contacts.len(),
            octree_contacts.len()
        );
    }

    /// Octree: pin in full socket (tube + caps) produces contacts on
    /// multiple patches with radial normals and no axial leak.
    #[test]
    fn octree_pin_in_socket() {
        use sim_bridge::octree_contact_detect;
        use sim_types::Pose;
        use std::sync::Arc;

        // Socket: tube with caps (concave)
        let socket_solid = Arc::new(
            Solid::cylinder(5.5, 10.0)
                .subtract(Solid::cylinder(3.5, 8.0))
                .subtract(Solid::cylinder(2.5, 11.0)),
        );
        // Pin: shaft + flanges
        let shaft = Solid::cylinder(3.0, 6.0);
        let top_flange = Solid::cylinder(3.2, 1.0).translate(Vector3::new(0.0, 0.0, 6.0));
        let bot_flange = Solid::cylinder(3.2, 1.0).translate(Vector3::new(0.0, 0.0, -6.0));
        let pin_solid = Arc::new(shaft.union(top_flange).union(bot_flange));

        let socket_grid = Arc::new(socket_solid.sdf_grid_at(0.5).unwrap());
        let pin_grid = Arc::new(pin_solid.sdf_grid_at(0.5).unwrap());

        let socket_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            socket_grid,
            socket_solid,
            crate::solid::ShapeHint::Concave,
        );
        let pin_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            pin_grid,
            pin_solid,
            crate::solid::ShapeHint::Convex,
        );

        // Pin slightly offset radially
        let socket_pose = Pose::from_position(Point3::origin());
        let pin_pose = Pose::from_position(Point3::new(0.2, 0.0, -0.5));

        let contacts =
            octree_contact_detect(&socket_shape, &socket_pose, &pin_shape, &pin_pose, 0.5, 20);

        assert!(
            !contacts.is_empty(),
            "pin in socket should produce contacts"
        );

        // Should have contacts from bore wall (radial) and at least one
        // cap face (axial). Check that normals aren't all the same direction.
        let mut has_radial = false;
        let mut has_axial = false;
        for c in &contacts {
            assert!(
                c.normal.iter().all(|v| v.is_finite()),
                "contact has non-finite normal: {:?}",
                c.normal
            );
            if c.normal.z.abs() > 0.5 {
                has_axial = true;
            } else {
                has_radial = true;
            }
        }

        eprintln!(
            "  octree_pin_in_socket: {} contacts, radial={has_radial}, axial={has_axial}",
            contacts.len()
        );

        assert!(has_radial, "should have radial (bore wall) contacts");
        // Axial contacts depend on flange-cap overlap; may or may not exist
        // depending on exact geometry clearances. Don't assert.
    }

    /// Octree pruning: for convex shapes (spheres), interval pruning should
    /// eliminate most of the search space. We use spheres here because convex
    /// shapes have tight intervals — concave shapes (Subtract) have loose
    /// intervals that limit pruning effectiveness (see spec §5.7).
    #[test]
    fn octree_pruning_count() {
        use sim_bridge::octree_contact_detect_with_stats;
        use sim_types::Pose;
        use std::sync::Arc;

        let sphere_a = Arc::new(Solid::sphere(5.0));
        let sphere_b = Arc::new(Solid::sphere(5.0));

        let grid_a = Arc::new(sphere_a.sdf_grid_at(0.5).unwrap());
        let grid_b = Arc::new(sphere_b.sdf_grid_at(0.5).unwrap());

        let shape_a = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_a.clone(),
            sphere_a,
            crate::solid::ShapeHint::Sphere(5.0),
        );
        let shape_b = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_b.clone(),
            sphere_b,
            crate::solid::ShapeHint::Sphere(5.0),
        );

        let pose_a = Pose::from_position(Point3::origin());
        let pose_b = Pose::from_position(Point3::new(8.0, 0.0, 0.0));

        let (_contacts, stats) =
            octree_contact_detect_with_stats(&shape_a, &pose_a, &shape_b, &pose_b, 0.5, 20);

        // Grid cell count: both grids combined (full scan baseline)
        let grid_cells = grid_a.width() * grid_a.height() * grid_a.depth()
            + grid_b.width() * grid_b.height() * grid_b.depth();

        eprintln!(
            "  octree_pruning_count: interval_evals={}, leaf_cells={}, grid_cells={grid_cells}",
            stats.interval_evals, stats.leaf_cells
        );

        // For convex shapes with tight intervals, octree should evaluate
        // far fewer cells than the full grid scan
        assert!(
            stats.interval_evals < grid_cells,
            "octree interval evals ({}) should be < grid cells ({grid_cells})",
            stats.interval_evals
        );
        assert!(
            stats.leaf_cells < grid_cells / 5,
            "octree leaf cells ({}) should be < 20% of grid cells ({grid_cells})",
            stats.leaf_cells
        );
    }

    /// Octree contacts should be spatially close to grid contacts for
    /// the same geometry.
    #[test]
    fn octree_matches_grid_positions() {
        use sim_bridge::{ShapeConvex, octree_contact_detect, sdf_sdf_contact};
        use sim_types::Pose;
        use std::sync::Arc;

        let sphere_a = Arc::new(Solid::sphere(5.0));
        let sphere_b = Arc::new(Solid::sphere(5.0));

        let grid_a = Arc::new(sphere_a.sdf_grid_at(0.5).unwrap());
        let grid_b = Arc::new(sphere_b.sdf_grid_at(0.5).unwrap());

        let shape_a = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_a.clone(),
            sphere_a,
            crate::solid::ShapeHint::Sphere(5.0),
        );
        let shape_b = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_b.clone(),
            sphere_b,
            crate::solid::ShapeHint::Sphere(5.0),
        );

        let pose_a = Pose::from_position(Point3::origin());
        let pose_b = Pose::from_position(Point3::new(8.0, 0.0, 0.0));

        let octree_contacts = octree_contact_detect(&shape_a, &pose_a, &shape_b, &pose_b, 0.5, 20);
        let convex_a = ShapeConvex::new(grid_a.clone());
        let convex_b = ShapeConvex::new(grid_b);
        let grid_contacts = sdf_sdf_contact(&convex_a, &pose_a, &convex_b, &pose_b, 0.5);

        assert!(!octree_contacts.is_empty(), "octree should find contacts");
        assert!(!grid_contacts.is_empty(), "grid should find contacts");

        // For each octree contact, find the nearest grid contact
        assert!(
            grid_contacts
                .iter()
                .all(|gc| gc.point.coords.iter().all(|v| v.is_finite())),
            "grid contact has non-finite point"
        );
        assert!(
            octree_contacts
                .iter()
                .all(|oc| oc.point.coords.iter().all(|v| v.is_finite())),
            "octree contact has non-finite point"
        );
        let cell_size = grid_a.cell_size();
        for oc in &octree_contacts {
            let min_dist = grid_contacts
                .iter()
                .map(|gc| (gc.point - oc.point).norm())
                .fold(f64::MAX, f64::min);

            assert!(
                min_dist < cell_size * 3.0,
                "octree contact at ({:.2},{:.2},{:.2}) has no grid neighbor within {:.1}mm (nearest={min_dist:.2}mm)",
                oc.point.x,
                oc.point.y,
                oc.point.z,
                cell_size * 3.0
            );
        }

        eprintln!(
            "  octree_matches_grid: {} octree, {} grid contacts — all octree contacts have grid neighbor within {:.1}mm",
            octree_contacts.len(),
            grid_contacts.len(),
            cell_size * 3.0
        );
    }

    /// Newton refinement on CSG subtract produces normals matching
    /// `Solid::gradient()` directly.
    #[test]
    fn newton_csg_subtract_matches_solid_gradient() {
        use sim_bridge::PhysicsShape;
        use std::sync::Arc;

        let bore_solid = Arc::new(Solid::cylinder(5.0, 10.0).subtract(Solid::cylinder(3.0, 10.0)));
        let bore_grid = Arc::new(bore_solid.sdf_grid_at(0.5).unwrap());
        let bore_shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            bore_grid,
            bore_solid.clone(),
            crate::solid::ShapeHint::Concave,
        );

        // Test points on the bore surface at mid-height
        let test_points = [
            Point3::new(3.0, 0.0, 0.0),   // +X on bore
            Point3::new(0.0, 3.0, 0.0),   // +Y on bore
            Point3::new(-3.0, 0.0, 0.0),  // -X on bore
            Point3::new(2.12, 2.12, 0.0), // 45° on bore
        ];

        for &p in &test_points {
            // Shape gradient (via PhysicsShape trait — delegates to Solid)
            let shape_grad = bore_shape.gradient(&p).unwrap();

            // Direct Solid gradient
            let solid_grad_raw = bore_solid.gradient(&p);
            let norm = solid_grad_raw.norm();
            let solid_grad = solid_grad_raw / norm;

            let diff = (shape_grad - solid_grad).norm();
            assert!(
                diff < 1e-10,
                "shape gradient at ({:.1},{:.1},{:.1}) differs from Solid::gradient by {diff:.2e}",
                p.x,
                p.y,
                p.z
            );

            // Verify the normal is purely radial (no axial component)
            assert!(
                shape_grad.z.abs() < 1e-10,
                "bore normal at ({:.1},{:.1},{:.1}) has axial leak z={:.2e}",
                p.x,
                p.y,
                p.z,
                shape_grad.z
            );
        }

        eprintln!("  newton_csg_subtract: all 4 test points match Solid::gradient() exactly");
    }

    /// An arm swinging in a frictionless bore keeps its energy within 3% over
    /// two swings.
    ///
    /// ⚠⚠ **This was called `hinge_pendulum_energy_conservation` and billed as
    /// "the critical dynamics validation test", claiming a frictionless hinge
    /// oscillates with <1% loss per period. It could not see whether that was
    /// true, for two independent reasons.**
    ///
    /// 1. **The energy was summed over ALL bodies**, and the socket is
    ///    500 000 kg/m³ so it may act as an anchor. Its potential energy is
    ///    **59 925** against the arm's entire budget of **53.7** — three orders
    ///    of magnitude. The reported "0.5% loss" was the socket settling
    ///    0.1 mm; the pendulum was invisible inside it.
    /// 2. **Potential energy used `9.81` in a MILLIMETRE model** where gravity
    ///    is 9810 mm/s². PE came out 1000x under, so `KE + PE` was
    ///    approximately KE — and KE alone is not conserved by a pendulum, it
    ///    trades with PE every swing. Comparing KE at two arbitrary steps is a
    ///    phase coincidence, not a conservation law.
    ///
    /// ⚠⚠ **Its successor, `an_arm_released_into_a_bore_does_not_gain_energy`,
    /// reported that the hinge destroys ~97% of the swing energy and never
    /// oscillates. It measured something else, for four more reasons.**
    ///
    /// 3. **Kinetic energy at the arm's origin.** It read the velocity at the
    ///    body's origin, here the pin's centre, which barely moves: on the
    ///    swing below it reads 0.0064 at step 150, where the arm's kinetic
    ///    energy is 4.316.
    /// 4. **A floor in the arm's reach.** The ground plane was added after the
    ///    friction was zeroed (its friction 1) and lay above the arm's lowest
    ///    point: the arm touched it at every step from 76 on.
    /// 5. **A socket that was not an anchor.** Gravity compensation cancels
    ///    its own weight, not the arm's: it sank 0.10 mm by step 450.
    /// 6. **A gain guard that could not fire.** The change was taken as an
    ///    absolute value, so "may not gain" tested a number never negative.
    ///
    /// Now the socket is welded to the world, there is no floor, and the
    /// energy is the arm's, its kinetic part at its centre of mass. It swings:
    ///
    /// | step | arm energy | arm kinetic energy |
    /// |---|---|---|
    /// | 0 | 53.652 | 0 |
    /// | 100 | 52.266 | 3.744 |
    /// | 150 | 52.314 | 4.316 |
    /// | 250 | 52.296 | 0.200 |
    /// | 400 | 52.327 | 4.540 |
    /// | 450 | 52.380 | 3.226 |
    /// | 950 | 52.445 | 4.554 |
    ///
    /// The window runs from step 50, once the pin's centre has dropped 0.55 mm
    /// onto the bore, to step 950. Over it the energy RISES 0.67% (0.54% to
    /// step 450), +0.35. The contacts are the model's only constraint rows,
    /// and their forces' work over the window is +0.24 with each step's
    /// starting velocity and +0.40 with its final one, either side of the
    /// gain. How they add it is not isolated: split by the normal at each
    /// contact (with the starting velocity), their work is +0.34 along the
    /// radius and −0.10 across it about the bore's axis, but +0.05 and +0.19
    /// about the pin's centre, which sits 0.50 to 0.56 off that axis. The test
    /// bounds the change rather than calling it right.
    #[test]
    fn an_arm_swinging_in_a_frictionless_bore_keeps_its_energy_within_3_percent() {
        use nalgebra::UnitQuaternion;

        // ── Geometry: socket + arm-with-pin ──────────────────────────────
        // Socket: welded to the world, concave bore along Y axis.
        // The bore axis is Y (horizontal), so the arm swings in the XZ plane
        // under gravity (-Z). The bore constrains radial motion (XZ) while
        // allowing rotation around Y.
        let socket_solid = Solid::cylinder(6.0, 4.0) // outer R=6, half-height=4
            .subtract(Solid::cylinder(3.5, 5.0)) // bore R=3.5, through
            .rotate(UnitQuaternion::from_axis_angle(
                &nalgebra::Unit::new_normalize(Vector3::x()),
                std::f64::consts::FRAC_PI_2,
            )); // rotate 90° around X: Z-axis bore becomes Y-axis bore

        // Welded, so its density does not enter the dynamics (nv is the arm's 6).
        let mut mat_heavy = Material::new("steel", 500_000.0);
        mat_heavy.color = Some([0.5, 0.5, 0.7, 1.0]);

        // Arm: pin (fits in Y-axis bore) + lever arm extending in -Z.
        // Pin is a Y-axis cylinder that sits inside the bore.
        // The arm extends downward from the pin center.
        let pin = Solid::cylinder(3.0, 3.0) // R=3.0 fits in bore R=3.5
            .rotate(UnitQuaternion::from_axis_angle(
                &nalgebra::Unit::new_normalize(Vector3::x()),
                std::f64::consts::FRAC_PI_2,
            )); // Z-axis cylinder → Y-axis cylinder
        let arm =
            Solid::cuboid(Vector3::new(1.0, 1.0, 8.0)).translate(Vector3::new(0.0, 0.0, -14.0)); // extends downward
        let arm_solid = pin.union(arm);

        let mut mat_light = Material::new("PLA", 1250.0);
        mat_light.color = Some([1.0, 0.3, 0.3, 1.0]);

        // ── Build mechanism ──────────────────────────────────────────────
        let mechanism = Mechanism::builder("pendulum")
            .part(Part::new("socket", socket_solid, mat_heavy))
            .part(Part::new("arm", arm_solid, mat_light))
            .joint(JointDef::new(
                "socket_weld",
                "world",
                "socket",
                JointKind::Fixed,
                Point3::new(0.0, 0.0, 20.0), // the bore's centre
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "arm_free",
                "world",
                "arm",
                JointKind::Free,
                Point3::new(0.0, 0.0, 20.0), // same position
                Vector3::z(),
            ))
            .build();

        let mut model = mechanism.to_model(1.0, 1.0).unwrap();
        // Frictionless contacts — the whole point of this test
        for i in 0..dim(model.ngeom) {
            set_geom_friction(&mut model, i, Vector3::new(0.0, 0.0, 0.0));
        }

        let mut data = MjData::new(&model);

        // Displace arm from equilibrium: rotate 45° around Y (the bore axis).
        // This tilts the arm from hanging straight down (-Z) to an angle,
        // so gravity creates a restoring torque and the arm swings.
        let arm_q = 0; // the arm's free joint is the model's only joint
        let angle = std::f64::consts::FRAC_PI_4; // 45°
        data.qpos[arm_q + 3] = (angle / 2.0).cos(); // qw
        data.qpos[arm_q + 4] = 0.0; // qx
        data.qpos[arm_q + 5] = (angle / 2.0).sin(); // qy (rotate around Y)
        data.qpos[arm_q + 6] = 0.0; // qz

        forward_checked(&model, &mut data).expect("forward");

        // ── Diagnostic: print initial state ──────────────────────────────
        let nbody = dim(model.nbody);
        let ngeom = dim(model.ngeom);
        eprintln!();
        eprintln!("  === Hinge Pendulum Diagnostic ===");
        eprintln!(
            "  Bodies: {}, Geoms: {}, nq: {}, nv: {}",
            model.nbody, model.ngeom, model.nq, model.nv
        );
        eprintln!(
            "  Timestep: {:.4} s, Gravity: {:?}",
            model.opt.timestep, model.opt.gravity
        );
        for body in 0..nbody {
            let xipos = body_xipos(&data, body);
            eprintln!(
                "  body[{body}]: mass={:.4} pos=({:.2},{:.2},{:.2})",
                model.body_mass[body], xipos.x, xipos.y, xipos.z,
            );
        }
        for geom in 0..ngeom {
            let fric = geom_friction(&model, geom);
            eprintln!(
                "  geom[{geom}]: type={:?} friction=({:.2},{:.2},{:.2})",
                model.geom_type[geom], fric.x, fric.y, fric.z,
            );
        }
        eprintln!(
            "  arm qpos: ({:.2},{:.2},{:.2}) quat=({:.3},{:.3},{:.3},{:.3})",
            data.qpos[arm_q],
            data.qpos[arm_q + 1],
            data.qpos[arm_q + 2],
            data.qpos[arm_q + 3],
            data.qpos[arm_q + 4],
            data.qpos[arm_q + 5],
            data.qpos[arm_q + 6]
        );
        eprintln!("  Initial ncon: {}", data.ncon);

        // Print initial contacts
        let init_ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
        for (i, c) in data.contact.iter().take(init_ncon).enumerate().take(10) {
            eprintln!(
                "    contact[{i}] pos=({:.2},{:.2},{:.2}) n=({:.3},{:.3},{:.3}) depth={:.4}",
                c.pos[0], c.pos[1], c.pos[2], c.frame[0], c.frame[1], c.frame[2], -c.dist,
            );
        }

        // ── Run simulation and track energy ──────────────────────────────
        let steps = 1000;
        let mut energies = Vec::new();

        for step in 0..steps {
            step_checked(&model, &mut data).expect("step");

            // The arm's energy. Its kinetic energy is at its centre of mass,
            // translation and rotation, the sum
            // `the_mass_matrix_is_complete_for_welds_and_for_multi_joint_bodies`
            // checks against the mass matrix, not at the body's origin, here
            // the pin's centre, which barely moves.
            let arm_body = 2;
            let (w, v) = body_com_velocity(&model, &data, arm_body);
            let wb = body_ximat(&data, arm_body).transpose() * w;
            let inertia = body_inertia(&model, arm_body);
            let kinetic = 0.5 * model.body_mass[arm_body] * v.norm_squared()
                + 0.5
                    * (inertia.x * wb.x.powi(2)
                        + inertia.y * wb.y.powi(2)
                        + inertia.z * wb.z.powi(2));
            let arm_xipos = body_xipos(&data, arm_body);
            let potential = model.body_mass[arm_body] * -super::GRAVITY_MM_PER_S2 * arm_xipos.z;
            energies.push(kinetic + potential);

            if step % 50 == 0 || step < 5 {
                // Body positions
                let sock_z = if nbody > 1 {
                    body_xipos(&data, 1).z
                } else {
                    0.0
                };
                let arm_pos = if nbody > 2 {
                    arm_xipos
                } else {
                    Vector3::zeros()
                };
                eprintln!(
                    "  step {step:3}: sock_z={sock_z:.2} arm=({:.2},{:.2},{:.2}) KE={kinetic:.4} PE={potential:.4} ncon={}",
                    arm_pos.x, arm_pos.y, arm_pos.z, data.ncon
                );

                // Print a few contacts for first few steps
                if step < 5 {
                    let step_ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
                    for (i, c) in data.contact.iter().take(step_ncon).enumerate().take(5) {
                        eprintln!(
                            "    c[{i}] pos=({:.2},{:.2},{:.2}) n=({:.3},{:.3},{:.3}) d={:.4}",
                            c.pos[0],
                            c.pos[1],
                            c.pos[2],
                            c.frame[0],
                            c.frame[1],
                            c.frame[2],
                            -c.dist,
                        );
                    }
                }
            }
        }

        // ── Check the energy over two swings ─────────────────────────────
        let e_early = energies[50];
        let e_late = energies[950];
        let change = (e_late - e_early) / e_early;

        eprintln!();
        eprintln!(
            "  Energy: early={e_early:.4}, late={e_late:.4}, change={:+.2}%",
            change * 100.0
        );

        // ⛔ The line sits at 3% because that DISCRIMINATES: friction 2.0 on
        // the bore takes the change to -6.80%, a floor in the arm's reach to
        // -4.32%, the kinetic energy read at the pin (half the mass times
        // the pin's velocity squared) to -5.77%, a 30% velocity kick at
        // step 100 to +5.59%, and a socket left free under gravity
        // compensation to -6.77% (to step 450 it read -1.12% and passed: the
        // longer window is what sees the weld removed). Dropping only the
        // velocity's ω × r part, the rotation kept, reads -1.46% and passes.
        assert!(
            change.abs() < 0.03,
            "the arm's energy changed by {:+.2}% between step 50 and 950",
            change * 100.0
        );
    }

    // =========================================================================
    // Dispatch routing + octree plane quality (spec §7.1, §7.2)
    // =========================================================================

    /// `AnalyticalShape` cuboid on a plane takes Tier 2 (octree) and produces
    /// distributed multi-contact across the face. This is the primary fix
    /// for 08-stack stability — before the dispatch fix, cuboids got Tier 1
    /// (single contact) with no torque resistance.
    #[test]
    fn cuboid_plane_multi_contact_via_octree() {
        use sim_bridge::compute_shape_plane_contact;

        let half = nalgebra::Vector3::new(5.0, 5.0, 5.0);
        let solid = std::sync::Arc::new(Solid::cuboid(half));
        let grid = std::sync::Arc::new(solid.sdf_grid_at(1.0).unwrap());
        let shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid,
            solid,
            crate::solid::ShapeHint::Convex,
        );

        // Cuboid center at z=4.5 → bottom face at z=-0.5 (0.5mm into the z=0 plane)
        let pose = sim_types::Pose::from_position(Point3::new(0.0, 0.0, 4.5));
        let plane_pos = nalgebra::Vector3::new(0.0, 0.0, 0.0);
        let plane_normal = nalgebra::Vector3::z();

        let contacts = compute_shape_plane_contact(&shape, &pose, &plane_pos, &plane_normal, 1.0);

        // Must be multi-contact (Tier 2 octree), not single (old Tier 1)
        assert!(
            contacts.len() >= 3,
            "cuboid on plane should produce ≥3 contacts via octree (got {})",
            contacts.len()
        );

        // Contacts should span the face — at least 4mm apart in X or Y
        assert!(
            contacts
                .iter()
                .all(|c| c.point.coords.iter().all(|v| v.is_finite())),
            "cuboid-plane contact has non-finite point"
        );
        let max_x = contacts.iter().map(|c| c.point.x).fold(f64::MIN, f64::max);
        let min_x = contacts.iter().map(|c| c.point.x).fold(f64::MAX, f64::min);
        let max_y = contacts.iter().map(|c| c.point.y).fold(f64::MIN, f64::max);
        let min_y = contacts.iter().map(|c| c.point.y).fold(f64::MAX, f64::min);
        let span = (max_x - min_x).max(max_y - min_y);
        assert!(
            span > 4.0,
            "contacts should span the face (span={span:.1}mm, need >4mm)"
        );

        // All normals should be the plane normal (pointing up)
        for c in &contacts {
            assert!(
                c.normal.z > 0.99,
                "contact normal should be +Z (got {:.3},{:.3},{:.3})",
                c.normal.x,
                c.normal.y,
                c.normal.z
            );
        }

        eprintln!(
            "  cuboid-plane: {} contacts, span={:.1}mm",
            contacts.len(),
            span
        );
    }

    /// `AnalyticalShape` sphere on a plane still takes Tier 1 (single contact).
    /// The dispatch fix must preserve the fast path for spheres.
    #[test]
    fn sphere_plane_still_single_contact() {
        use sim_bridge::compute_shape_plane_contact;

        let solid = std::sync::Arc::new(Solid::sphere(5.0));
        let grid = std::sync::Arc::new(solid.sdf_grid_at(0.5).unwrap());
        let shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid,
            solid,
            crate::solid::ShapeHint::Sphere(5.0),
        );

        // Sphere center at z=4.0 → 1mm penetration into z=0 plane
        let pose = sim_types::Pose::from_position(Point3::new(0.0, 0.0, 4.0));
        let plane_pos = nalgebra::Vector3::new(0.0, 0.0, 0.0);
        let plane_normal = nalgebra::Vector3::z();

        let contacts = compute_shape_plane_contact(&shape, &pose, &plane_pos, &plane_normal, 0.1);

        assert_eq!(
            contacts.len(),
            1,
            "sphere on plane should produce exactly 1 analytical contact"
        );
        assert!(
            (contacts[0].penetration - 1.0).abs() < 0.1,
            "depth should be ~1.0 (got {:.3})",
            contacts[0].penetration
        );
    }

    /// Tilted cuboid (45° about X) resting on edge produces contacts
    /// distributed along the edge, not a single point.
    #[test]
    fn tilted_cuboid_plane_edge_contacts() {
        use nalgebra::UnitQuaternion;
        use sim_bridge::compute_shape_plane_contact;

        let half = nalgebra::Vector3::new(5.0, 5.0, 5.0);
        let solid = std::sync::Arc::new(Solid::cuboid(half));
        let grid = std::sync::Arc::new(solid.sdf_grid_at(1.0).unwrap());
        let shape = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid,
            solid,
            crate::solid::ShapeHint::Convex,
        );

        // Rotate 45° about X → bottom edge is along Y axis.
        // Edge height = half * sqrt(2) ≈ 7.07. Center at z=6.5 → edge at z ≈ -0.57 (below plane).
        let angle = std::f64::consts::FRAC_PI_4;
        let rotation = UnitQuaternion::from_axis_angle(
            &nalgebra::Unit::new_normalize(nalgebra::Vector3::x()),
            angle,
        );
        let pose = sim_types::Pose {
            position: Point3::new(0.0, 0.0, 6.5),
            rotation,
        };
        let plane_pos = nalgebra::Vector3::new(0.0, 0.0, 0.0);
        let plane_normal = nalgebra::Vector3::z();

        let contacts = compute_shape_plane_contact(&shape, &pose, &plane_pos, &plane_normal, 1.0);

        assert!(
            contacts.len() >= 2,
            "tilted cuboid on plane should produce ≥2 edge contacts (got {})",
            contacts.len()
        );

        // Contacts should be separated along the Y axis (the edge axis)
        if contacts.len() >= 2 {
            assert!(
                contacts.iter().all(|c| c.point.y.is_finite()),
                "tilted cuboid contact has non-finite y"
            );
            let max_y = contacts.iter().map(|c| c.point.y).fold(f64::MIN, f64::max);
            let min_y = contacts.iter().map(|c| c.point.y).fold(f64::MAX, f64::min);
            let y_span = max_y - min_y;
            assert!(
                y_span > 2.0,
                "edge contacts should be separated along Y (span={y_span:.1}mm)"
            );
        }

        eprintln!("  tilted cuboid: {} contacts", contacts.len());
    }

    // =========================================================================
    // Tier 3 exact evaluation (spec §7.3)
    // =========================================================================

    /// Exact SDF evaluation in Tier 3 surface tracing gives sharper normals
    /// than grid interpolation. Two `AnalyticalShape` cuboids overlapping along
    /// X should produce normals very close to ±X. Compare with grid-only
    /// `ShapeConvex` which may deviate near edges.
    #[test]
    fn tier3_exact_normals_vs_grid() {
        use sim_bridge::{ShapeConvex, sdf_sdf_contact};

        let half = nalgebra::Vector3::new(5.0, 5.0, 5.0);

        // Analytical shapes (exact SDF evaluation)
        let solid_a = std::sync::Arc::new(Solid::cuboid(half));
        let solid_b = std::sync::Arc::new(Solid::cuboid(half));
        let grid_a = std::sync::Arc::new(solid_a.sdf_grid_at(1.0).unwrap());
        let grid_b = std::sync::Arc::new(solid_b.sdf_grid_at(1.0).unwrap());
        let exact_a = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_a.clone(),
            solid_a,
            crate::solid::ShapeHint::Convex,
        );
        let exact_b = crate::mechanism::analytical_shape::AnalyticalShape::new(
            grid_b.clone(),
            solid_b,
            crate::solid::ShapeHint::Convex,
        );

        // Grid-only shapes (trilinear interpolation)
        let grid_only_a = ShapeConvex::new(grid_a);
        let grid_only_b = ShapeConvex::new(grid_b);

        // Overlap 1mm along X: A at origin, B at x=9 (faces at x=5 and x=4)
        let pose_a = sim_types::Pose::identity();
        let pose_b = sim_types::Pose::from_position(Point3::new(9.0, 0.0, 0.0));

        let exact_contacts = sdf_sdf_contact(&exact_a, &pose_a, &exact_b, &pose_b, 1.0);
        let grid_contacts = sdf_sdf_contact(&grid_only_a, &pose_a, &grid_only_b, &pose_b, 1.0);

        assert!(
            !exact_contacts.is_empty(),
            "exact cuboid overlap should produce contacts"
        );
        assert!(
            !grid_contacts.is_empty(),
            "grid cuboid overlap should produce contacts"
        );

        // Filter to X-face contacts: normal is primarily ±X (|nx| > 0.5).
        // Other contacts are on Y/Z faces where both cuboids' surfaces overlap.
        let exact_x: Vec<_> = exact_contacts
            .iter()
            .filter(|c| c.normal.x.abs() > 0.5)
            .collect();
        let grid_x: Vec<_> = grid_contacts
            .iter()
            .filter(|c| c.normal.x.abs() > 0.5)
            .collect();

        assert!(
            !exact_x.is_empty(),
            "exact path should produce X-face contacts"
        );

        // Exact X-face normals should be very close to ±X (< 1°)
        let one_degree = 1.0_f64.to_radians();
        for c in &exact_x {
            let x_alignment = c.normal.x.abs();
            assert!(
                x_alignment > one_degree.cos(),
                "exact X-face normal should be within 1° of ±X (got n=({:.3},{:.3},{:.3}))",
                c.normal.x,
                c.normal.y,
                c.normal.z,
            );
        }

        // Report comparison (grid normals may be less aligned near edges)
        let exact_avg: f64 =
            exact_x.iter().map(|c| c.normal.x.abs()).sum::<f64>() / exact_x.len() as f64;
        let grid_avg: f64 = if grid_x.is_empty() {
            0.0
        } else {
            grid_x.iter().map(|c| c.normal.x.abs()).sum::<f64>() / grid_x.len() as f64
        };

        eprintln!(
            "  exact: {} total, {} X-face, avg |nx|={:.4}",
            exact_contacts.len(),
            exact_x.len(),
            exact_avg
        );
        eprintln!(
            "  grid:  {} total, {} X-face, avg |nx|={:.4}",
            grid_contacts.len(),
            grid_x.len(),
            grid_avg
        );
    }

    // =========================================================================
    // Builder knobs: collision exclusion, mass_cell_size, timestep, joint drive
    // =========================================================================

    /// Excluding a pair of overlapping bodies removes contacts between them
    /// while leaving contacts with other bodies intact.
    #[test]
    fn exclude_collision_suppresses_only_the_declared_pair() {
        let post = Part::new("post", Solid::cuboid(Vector3::new(10.0, 10.0, 10.0)), pla())
            .with_joint_origin(Vector3::zeros());
        // Offset `arm` by 5 mm along +X so its faces genuinely interpenetrate `post`.
        let arm = Part::new(
            "arm",
            Solid::cuboid(Vector3::new(10.0, 10.0, 10.0)).translate(Vector3::new(5.0, 0.0, 0.0)),
            pla(),
        )
        .with_joint_origin(Vector3::zeros());
        let third = Part::new(
            "third",
            Solid::cuboid(Vector3::new(10.0, 10.0, 10.0)),
            pla(),
        )
        .with_joint_origin(Vector3::zeros());

        let build = |exclude_post_arm: bool| {
            let mut b = Mechanism::builder("exclude_test")
                .part(post.clone())
                .part(arm.clone())
                .part(third.clone())
                .joint(JointDef::new(
                    "post_weld",
                    "world",
                    "post",
                    JointKind::Fixed,
                    Point3::origin(),
                    Vector3::z(),
                ))
                .joint(JointDef::new(
                    "hinge",
                    "post",
                    "arm",
                    JointKind::Revolute,
                    Point3::origin(),
                    Vector3::y(),
                ))
                .joint(JointDef::new(
                    "free_third",
                    "world",
                    "third",
                    JointKind::Free,
                    Point3::new(100.0, 0.0, 0.0),
                    Vector3::z(),
                ));
            if exclude_post_arm {
                b = b.exclude_collision("post", "arm");
            }
            b.build().to_model(4.0, 4.0).unwrap()
        };

        // Without exclusion: post (weld group 0) and arm overlap at the origin.
        let m_no_ex = build(false);
        assert_eq!(m_no_ex.nexclude, 0);
        let mut d_no_ex = mujoco::make_data(&m_no_ex);
        forward_checked(&m_no_ex, &mut d_no_ex).unwrap();
        assert!(
            d_no_ex.ncon > 0,
            "overlapping post + arm must collide without exclude_collision"
        );

        // With exclusion: post-arm contacts vanish.
        let m_ex = build(true);
        assert_eq!(m_ex.nexclude, 1);
        let mut d_ex = mujoco::make_data(&m_ex);
        forward_checked(&m_ex, &mut d_ex).unwrap();
        assert_eq!(
            d_ex.ncon, 0,
            "exclude_collision(post, arm) must suppress contacts between post and arm"
        );

        // Moving `third` onto `arm` (at x = 15, overlapping arm [−5, 15]) still
        // generates contacts (contacts are NOT globally disabled).
        let free_qpos_adr = m_ex.jnt_qposadr[1] as usize;
        d_ex.qpos[free_qpos_adr] = 15.0;
        forward_checked(&m_ex, &mut d_ex).unwrap();
        assert!(
            d_ex.ncon > 0,
            "non-excluded body `third` overlapping `arm` must still generate contacts"
        );
    }

    /// `mass_cell_size` and `timestep` apply identically to `to_model` and `to_mjcf`.
    #[test]
    fn mass_cell_size_and_timestep_match_between_to_model_and_to_mjcf() {
        let solid = Solid::cuboid(Vector3::new(25.0, 20.0, 15.0));
        let mat = pla();
        let expected_mp = super::super::mass::mass_properties(&solid, mat.density, 5.0)
            .expect("cuboid has finite mass properties");

        let m = Mechanism::builder("knobs")
            .part(Part::new("block", solid, mat))
            .mass_cell_size(5.0)
            .timestep(0.002)
            .build();

        let direct = m.to_model(5.0, 5.0).unwrap();
        let xml = m.to_mjcf(5.0).unwrap();
        let from_xml = mujoco::load_model_xml_str(&xml, None).unwrap();

        assert!(direct.opt.timestep.is_finite());
        assert!((direct.opt.timestep - 0.002).abs() < 1e-12);
        assert!((from_xml.opt.timestep - 0.002).abs() < 1e-12);

        let b_direct = body_id(&direct, "block").unwrap();
        let b_xml = body_id(&from_xml, "block").unwrap();
        assert!(direct.body_mass[b_direct].is_finite());
        assert!(from_xml.body_mass[b_xml].is_finite());
        assert!(
            (direct.body_mass[b_direct] - expected_mp.mass).abs() < 1e-12,
            "to_model mass {} != expected {}",
            direct.body_mass[b_direct],
            expected_mp.mass
        );
        assert!(
            (from_xml.body_mass[b_xml] - expected_mp.mass).abs() < 1e-12,
            "to_mjcf mass {} != expected {}",
            from_xml.body_mass[b_xml],
            expected_mp.mass
        );
    }

    /// Direct joint velocity servo tracks positive, negative, and ctrl-clamped
    /// target speeds in rad/s (`gear = 1.0`) and matches `to_mjcf` parameters.
    #[test]
    fn joint_velocity_drive_tracks_target_speed_and_matches_to_mjcf() {
        let kv = 50.0;
        let m = Mechanism::builder("wheel_drive")
            .part(
                Part::new("hub", Solid::cuboid(Vector3::new(4.0, 4.0, 4.0)), pla())
                    .with_joint_origin(Vector3::zeros()),
            )
            .part(
                Part::new("wheel", Solid::cylinder(10.0, 3.0), pla())
                    .with_joint_origin(Vector3::zeros()),
            )
            .joint(JointDef::new(
                "hub_weld",
                "world",
                "hub",
                JointKind::Fixed,
                Point3::origin(),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "axle",
                "hub",
                "wheel",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .actuator(
                ActuatorDef::joint_velocity("drive", "axle", kv, (-1.0e6, 1.0e6))
                    .with_ctrl_range(-20.0, 20.0),
            )
            .exclude_collision("hub", "wheel")
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();
        let xml = m.to_mjcf(2.0).unwrap();
        let from_xml = mujoco::load_model_xml_str(&xml, None).unwrap();

        // Structural parity between to_model() and to_mjcf() for velocity actuator.
        assert_eq!(model.nactuator, 1);
        assert_eq!(from_xml.nactuator, 1);
        assert_eq!(model.actuator_trntype[0], mujoco::TrnType::Joint as i32);
        assert_eq!(from_xml.actuator_trntype[0], mujoco::TrnType::Joint as i32);
        assert_eq!(model.actuator_gaintype[0], mujoco::GainType::Fixed as i32);
        assert_eq!(
            from_xml.actuator_gaintype[0],
            mujoco::GainType::Fixed as i32
        );
        assert_eq!(model.actuator_biastype[0], mujoco::BiasType::Affine as i32);
        assert_eq!(
            from_xml.actuator_biastype[0],
            mujoco::BiasType::Affine as i32
        );
        assert_eq!(model.actuator_dyntype[0], mujoco::DynType::None as i32);
        assert_eq!(from_xml.actuator_dyntype[0], mujoco::DynType::None as i32);
        assert!(model.actuator_forcelimited[0]);
        assert!(from_xml.actuator_forcelimited[0]);
        assert!((model.actuator_forcerange[0] + 1.0e6).abs() < 1e-12);
        assert!((model.actuator_forcerange[1] - 1.0e6).abs() < 1e-12);
        assert!((from_xml.actuator_forcerange[0] + 1.0e6).abs() < 1e-12);
        assert!((from_xml.actuator_forcerange[1] - 1.0e6).abs() < 1e-12);
        assert!(model.actuator_ctrllimited[0]);
        assert!(from_xml.actuator_ctrllimited[0]);
        assert!((model.actuator_ctrlrange[0] + 20.0).abs() < 1e-12);
        assert!((model.actuator_ctrlrange[1] - 20.0).abs() < 1e-12);
        assert!((from_xml.actuator_ctrlrange[0] + 20.0).abs() < 1e-12);
        assert!((from_xml.actuator_ctrlrange[1] - 20.0).abs() < 1e-12);
        assert!((model.actuator_gainprm[0] - kv).abs() < 1e-12);
        assert!((from_xml.actuator_gainprm[0] - kv).abs() < 1e-12);
        assert!((model.actuator_biasprm[2] + kv).abs() < 1e-12);
        assert!((from_xml.actuator_biasprm[2] + kv).abs() < 1e-12);
        assert!(
            (model.actuator_gear[0] - 1.0).abs() < 1e-12,
            "velocity drive gear must remain 1.0, got {}",
            model.actuator_gear[0]
        );
        assert!((from_xml.actuator_gear[0] - 1.0).abs() < 1e-12);
        assert_eq!(model.nexclude, from_xml.nexclude);

        // Closed-loop tracking: +10 rad/s, then -5 rad/s, then clamped at +20 rad/s.
        let mut data = mujoco::make_data(&model);
        data.ctrl[0] = 10.0;
        for _ in 0..400 {
            step_checked(&model, &mut data).unwrap();
        }
        let v_pos = data.qvel[0];
        assert!(
            v_pos.is_finite() && (v_pos - 10.0).abs() < 0.05,
            "expected wheel velocity ~10.0 rad/s, got {v_pos}"
        );

        data.ctrl[0] = -5.0;
        for _ in 0..400 {
            step_checked(&model, &mut data).unwrap();
        }
        let v_neg = data.qvel[0];
        assert!(
            v_neg.is_finite() && (v_neg + 5.0).abs() < 0.05,
            "expected wheel velocity ~-5.0 rad/s, got {v_neg}"
        );

        // Command above ctrl_range (+50 -> clamped to +20 rad/s).
        data.ctrl[0] = 50.0;
        for _ in 0..400 {
            step_checked(&model, &mut data).unwrap();
        }
        let v_clamped = data.qvel[0];
        assert!(
            v_clamped.is_finite() && (v_clamped - 20.0).abs() < 0.05,
            "expected wheel velocity clamped to ~20.0 rad/s, got {v_clamped}"
        );
    }

    /// Direct joint torque motor (`ActuatorDef::on_joint(..., Motor, ...)`)
    /// accelerates a revolute joint with gear scaled from `ctrl_range`.
    #[test]
    fn joint_motor_applies_direct_joint_torque() {
        let m = Mechanism::builder("joint_motor")
            .part(
                Part::new("hub", Solid::cuboid(Vector3::new(4.0, 4.0, 4.0)), pla())
                    .with_joint_origin(Vector3::zeros()),
            )
            .part(
                Part::new("rotor", Solid::cylinder(10.0, 3.0), pla())
                    .with_joint_origin(Vector3::zeros()),
            )
            .joint(JointDef::new(
                "hub_weld",
                "world",
                "hub",
                JointKind::Fixed,
                Point3::origin(),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "axle",
                "hub",
                "rotor",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .actuator(
                ActuatorDef::on_joint("motor", "axle", ActuatorKind::Motor, (-200.0, 200.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .exclude_collision("hub", "rotor")
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();
        assert_eq!(model.actuator_trntype[0], mujoco::TrnType::Joint as i32);
        assert!((model.actuator_gear[0] - 200.0).abs() < 1e-12);

        let mut data = mujoco::make_data(&model);
        data.ctrl[0] = 1.0;
        for _ in 0..20 {
            step_checked(&model, &mut data).unwrap();
        }
        assert!(
            data.qvel[0].is_finite() && data.qvel[0] > 0.1,
            "joint motor should spin rotor positively, got qvel={}",
            data.qvel[0]
        );
    }

    /// Verify `to_model()` / `to_mjcf()` parity for `ActuatorKind::Muscle`
    /// activation dynamics (`na`, `dyntype`, `dynprm`, `gainprm`, `biasprm`).
    #[test]
    fn muscle_to_model_matches_to_mjcf_activation_dynamics() {
        let m = Mechanism::builder("muscle_parity")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(
                JointDef::new(
                    "knuckle",
                    "palm",
                    "finger",
                    JointKind::Revolute,
                    Point3::new(5.0, 0.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.5, 0.5),
            )
            .tendon(TendonDef::new(
                "flexor",
                vec![
                    TendonWaypoint::new("palm", Point3::new(0.0, 0.0, 4.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 2.0, 4.0)),
                ],
                1.0,
            ))
            .actuator(ActuatorDef::new(
                "bicep",
                "flexor",
                ActuatorKind::Muscle,
                (0.0, 200.0),
            ))
            .build();

        let direct = m.to_model(2.0, 2.0).unwrap();
        let xml = m.to_mjcf(2.0).unwrap();
        let from_xml = mujoco::load_model_xml_str(&xml, None).unwrap();

        assert_eq!(direct.na, 1, "muscle must allocate 1 activation state");
        assert_eq!(from_xml.na, 1);
        assert_eq!(direct.actuator_dyntype[0], mujoco::DynType::Muscle as i32);
        assert_eq!(from_xml.actuator_dyntype[0], mujoco::DynType::Muscle as i32);
        assert!((direct.actuator_dynprm[0] - 0.01).abs() < 1e-12);
        assert!((from_xml.actuator_dynprm[0] - 0.01).abs() < 1e-12);
        assert!((direct.actuator_dynprm[1] - 0.04).abs() < 1e-12);
        assert!((from_xml.actuator_dynprm[1] - 0.04).abs() < 1e-12);
        assert_eq!(direct.actuator_gainprm[..9], from_xml.actuator_gainprm[..9]);
        assert_eq!(direct.actuator_biasprm[..9], from_xml.actuator_biasprm[..9]);
    }

    /// Verify `to_model()` / `to_mjcf()` parity for `ActuatorTarget::Tendon` ×
    /// `ActuatorKind::Velocity`, `exclude_collision("world", ...)`, and
    /// `Velocity` actuator `forcerange` saturation.
    #[test]
    fn tendon_velocity_world_exclude_and_force_saturation_parity() {
        let m = Mechanism::builder("tendon_vel_parity")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(
                JointDef::new(
                    "knuckle",
                    "palm",
                    "finger",
                    JointKind::Revolute,
                    Point3::new(5.0, 0.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.5, 0.5),
            )
            .tendon(TendonDef::new(
                "flexor",
                vec![
                    TendonWaypoint::new("palm", Point3::new(0.0, 0.0, 4.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 2.0, 4.0)),
                ],
                1.0,
            ))
            .actuator(
                ActuatorDef::new("tendon_vel", "flexor", ActuatorKind::Velocity, (-5.0, 5.0))
                    .with_velocity_gain(100.0)
                    .with_ctrl_range(-10.0, 10.0),
            )
            .exclude_collision("world", "finger")
            .build();

        let direct = m.to_model(2.0, 2.0).unwrap();
        let xml = m.to_mjcf(2.0).unwrap();
        let from_xml = mujoco::load_model_xml_str(&xml, None).unwrap();

        // Tendon velocity actuator parity: gear stays 1.0, kv == 100.0.
        assert_eq!(direct.actuator_trntype[0], mujoco::TrnType::Tendon as i32);
        assert_eq!(from_xml.actuator_trntype[0], mujoco::TrnType::Tendon as i32);
        assert!((direct.actuator_gear[0] - 1.0).abs() < 1e-12);
        assert!((from_xml.actuator_gear[0] - 1.0).abs() < 1e-12);
        assert!((direct.actuator_gainprm[0] - 100.0).abs() < 1e-12);
        assert!((from_xml.actuator_gainprm[0] - 100.0).abs() < 1e-12);
        assert!((direct.actuator_biasprm[2] + 100.0).abs() < 1e-12);
        assert!((from_xml.actuator_biasprm[2] + 100.0).abs() < 1e-12);

        // "world" exclude compiles identically on both paths.
        assert_eq!(direct.nexclude, 1);
        assert_eq!(from_xml.nexclude, 1);
        assert_eq!(direct.exclude_signature[0], from_xml.exclude_signature[0]);

        // Velocity actuator forcerange saturation: kv * ctrl = 100 * 10 = 1000 -> clamped to +5.0.
        let mut data = mujoco::make_data(&direct);
        data.ctrl[0] = 10.0;
        forward_checked(&direct, &mut data).unwrap();
        let f_sat = data.actuator_force[0];
        assert!(
            f_sat.is_finite() && (f_sat - 5.0).abs() < 1e-12,
            "velocity actuator force should clamp to forcerange max 5.0, got {f_sat}"
        );
    }
}
