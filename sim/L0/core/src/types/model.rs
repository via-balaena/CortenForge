//! Model struct definition and field accessors.
//!
//! [`Model`] describes the simulated system: kinematic tree, joint
//! definitions, geometries, constraints, and options. It is constructed by
//! sim-mjcf's model builder; the pipeline stages read it and do not write it.
//! Its fields are public and may be edited between steps, after which
//! [`Model::recompute_derived`] recomputes the fields derived from them.

use nalgebra::{DVector, UnitQuaternion, Vector3};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

use crate::plugin::{Plugin, PluginCapabilities, PluginStage};

// Imports from sibling modules
use super::enums::{
    ActuatorDynamics, ActuatorTransmission, BiasType, EqualityType, FlexBendingType,
    FlexSelfCollide, GainType, GeomType, Integrator, InterpolationType, JacobianType, MjJointType,
    MjObjectType, MjSensorDataType, MjSensorType, SameFrame, SleepPolicy, SolverType, TendonType,
    WrapType,
};

// Imports from sibling modules
use super::contact_types::ContactPair;
use super::keyframe::Keyframe;

// External crate types used by Model fields
use crate::heightfield::HeightFieldData;
use crate::mesh::TriangleMeshData;
use crate::sdf::shape::PhysicsShape;

/// The model (like mjModel): the kinematic tree structure, body properties,
/// joint properties, and simulation options.
///
/// Its fields are public and may be edited between steps; after editing one
/// that other fields are derived from, call [`Model::recompute_derived`] (its
/// doc lists which).
///
/// # Memory Layout
///
/// Arrays are indexed by their respective IDs:
/// - `body_*` arrays indexed by `body_id` (0 = world)
/// - `jnt_*` arrays indexed by `joint_id`
/// - `dof_*` arrays indexed by `dof_id` (velocity dimension index)
/// - `geom_*` arrays indexed by `geom_id`
/// - `actuator_*` arrays indexed by `actuator_id`
#[derive(Debug, Clone)]
#[allow(non_snake_case)] // qLD_* matches MuJoCo naming convention
pub struct Model {
    // ==================== Metadata ====================
    /// Model name (from MJCF model attribute or URDF robot name).
    pub name: String,

    // ==================== Dimensions ====================
    /// Number of generalized position coordinates (includes quaternions).
    pub nq: usize,
    /// Number of generalized velocity coordinates (DOFs, always <= nq).
    pub nv: usize,
    /// Number of bodies (including world body 0).
    pub nbody: usize,
    /// Number of joints.
    pub njnt: usize,
    /// Number of collision geometries.
    pub ngeom: usize,
    /// Number of sites (attachment points).
    pub nsite: usize,
    /// Number of actuators.
    pub nu: usize,
    /// Number of activation states (for muscle/filter actuators).
    pub na: usize,
    /// Number of mocap bodies. Mocap arrays are indexed 0..nmocap.
    pub nmocap: usize,
    /// Number of keyframes parsed from MJCF `<keyframe>`.
    pub nkeyframe: usize,

    // ==================== Flex Dimensions ====================
    /// Number of flex objects.
    pub nflex: usize,
    /// Total flex vertices across all flex objects.
    pub nflexvert: usize,
    /// Total flex edges across all flex objects.
    pub nflexedge: usize,
    /// Total flex elements (triangles for dim=2, tetrahedra for dim=3).
    pub nflexelem: usize,
    /// Total bending hinges (pairs of adjacent elements sharing an edge).
    pub nflexhinge: usize,
    // (§27F) nq_rigid/nv_rigid removed — flex DOFs are now real body DOFs.

    // ==================== Kinematic Trees (§16.0) ====================
    /// Number of kinematic trees (excluding world body).
    pub ntree: usize,
    /// First body index for tree `t` (length `ntree`).
    pub tree_body_adr: Vec<usize>,
    /// Number of bodies in tree `t` (length `ntree`).
    pub tree_body_num: Vec<usize>,
    /// First DOF index for tree `t` (length `ntree`).
    pub tree_dof_adr: Vec<usize>,
    /// Number of DOFs in tree `t` (length `ntree`).
    pub tree_dof_num: Vec<usize>,
    /// Tree index for each body; a static body (the world and every body
    /// welded to it) has `usize::MAX`. Length `nbody`.
    pub body_treeid: Vec<usize>,
    /// Tree index for each DOF (length `nv`).
    pub dof_treeid: Vec<usize>,
    /// Per-tree sleep policy (computed at model build, length `ntree`).
    pub tree_sleep_policy: Vec<SleepPolicy>,
    /// Per-DOF length scale for the sleep test (length `nv`): 1 for a
    /// translational DOF, the size of its body for a rotational one (MuJoCo's
    /// `dof_length`).
    pub dof_length: Vec<f64>,
    /// Sleep velocity tolerance. A tree whose DOFs all have
    /// `dof_length[dof] * |qvel[dof]|` below it for `MIN_AWAKE` consecutive
    /// steps is eligible for sleep (MuJoCo's `treeCanSleep`). Default: `1e-4`.
    pub sleep_tolerance: f64,

    // ==================== Body Tree (indexed by body_id, 0 = world) ====================
    /// Parent body index (0 for root bodies attached to world).
    pub body_parent: Vec<usize>,
    /// Root body of kinematic tree (for multi-tree systems).
    pub body_rootid: Vec<usize>,
    /// First joint index for this body in jnt_* arrays; `None` for a body
    /// with no joints, where MuJoCo 3.5.0 stores −1 (`user_model.cc:2684`).
    pub body_jnt_adr: Vec<Option<usize>>,
    /// Number of joints attached to this body.
    pub body_jnt_num: Vec<usize>,
    /// First DOF index for this body in dof_* and qvel arrays; `None` for a
    /// body with no DOFs, where MuJoCo 3.5.0 stores −1 (`user_model.cc:2686`).
    pub body_dof_adr: Vec<Option<usize>>,
    /// Number of DOFs for this body.
    pub body_dof_num: Vec<usize>,
    /// First geom index for this body: its geoms are `body_geom_adr` to
    /// `body_geom_adr + body_geom_num` where they are numbered together (an
    /// MJCF-loaded model's are). Collision and the geom-distance sensors take
    /// each body's geoms from `geom_body`, so a model built in code that
    /// numbers them otherwise (`add_ground_plane` on a world that holds geoms)
    /// collides them all and its sensors read them. `None` for a body with no
    /// geoms, where MuJoCo 3.5.0 stores −1 (`user_model.cc:2688`).
    pub body_geom_adr: Vec<Option<usize>>,
    /// Number of geoms attached to this body.
    pub body_geom_num: Vec<usize>,

    // Body properties (in body-local frame)
    /// Position offset from parent joint frame to body frame.
    pub body_pos: Vec<Vector3<f64>>,
    /// Orientation offset from parent joint frame to body frame.
    pub body_quat: Vec<UnitQuaternion<f64>>,
    /// Center of mass position in body frame.
    pub body_ipos: Vec<Vector3<f64>>,
    /// Inertial frame orientation in body frame.
    pub body_iquat: Vec<UnitQuaternion<f64>>,
    /// Body mass in kg.
    pub body_mass: Vec<f64>,
    /// Diagonal inertia in principal axes (`body_iquat` frame).
    pub body_inertia: Vec<Vector3<f64>>,
    /// Optional body names for lookup.
    pub body_name: Vec<Option<String>>,
    /// Total mass of subtree rooted at this body (precomputed).
    /// `body_subtreemass[0]` is total mass of entire system.
    pub body_subtreemass: Vec<f64>,
    /// Maps body_id to mocap array index. `None` for non-mocap bodies.
    /// Length: nbody.
    ///
    /// **Ordering invariant:** Mocap IDs are assigned sequentially during body
    /// processing in topological order. Since the body traversal visits
    /// parents before children, and mocap bodies must be direct world children,
    /// all mocap bodies are visited before any non-world-child body. The
    /// mocap_id for body B equals the count of mocap bodies with body_id < B.
    /// This invariant is relied upon by `make_data()` and `Data::reset()`,
    /// which iterate bodies in order and use `enumerate()` to correlate with
    /// mocap array indices.
    pub body_mocapid: Vec<Option<usize>>,
    /// Per-body gravity compensation factor (length `nbody`).
    /// 0=none, 1=full, >1=over-compensate, <0=amplify gravity.
    pub body_gravcomp: Vec<f64>,
    /// Count of bodies with `body_gravcomp != 0.0` (early-exit optimization).
    pub ngravcomp: usize,

    /// Per-body inverse weight for diagonal approximation (length `nbody`).
    /// `body_invweight0[b][0]` = 1 / (total mass of subtree rooted at body b).
    /// `body_invweight0[b][1]` = 1 / (trace of subtree rotational inertia at body b).
    /// Computed at build time from the mass distribution at `qpos0`.
    /// MuJoCo ref: `setInertia()` in `engine_setconst.c`.
    pub body_invweight0: Vec<[f64; 2]>,

    // ==================== Joints (indexed by jnt_id) ====================
    /// Joint type (Hinge, Slide, Ball, Free).
    pub jnt_type: Vec<MjJointType>,
    /// Body this joint belongs to (the child body).
    pub jnt_body: Vec<usize>,
    /// Start index in qpos array.
    pub jnt_qpos_adr: Vec<usize>,
    /// Start index in qvel/qacc arrays.
    pub jnt_dof_adr: Vec<usize>,
    /// Joint anchor position in body frame.
    pub jnt_pos: Vec<Vector3<f64>>,
    /// Joint axis for hinge/slide (in body frame).
    pub jnt_axis: Vec<Vector3<f64>>,
    /// Whether joint has limits.
    pub jnt_limited: Vec<bool>,
    /// Joint limits [min, max] (a limited ball's: 0 and the second bound). A
    /// joint that is not limited keeps the range it was given: from MJCF, as
    /// written (a hinge's or a ball's in degrees if the compiler reads them),
    /// `(0, 0)` when none, as MuJoCo stores it.
    pub jnt_range: Vec<(f64, f64)>,
    /// Spring stiffness coefficient (N/rad for hinge, N/m for slide).
    /// Applied as: τ = -stiffness * (q - springref)
    pub jnt_stiffness: Vec<f64>,
    /// Spring equilibrium position (rad for hinge, m for slide).
    /// This is the position where spring force is zero.
    /// Distinct from `qpos0` which is the initial position at model load.
    pub jnt_springref: Vec<f64>,
    /// Damping coefficient (Ns/rad for hinge, Ns/m for slide).
    /// Applied as: τ = -damping * qvel
    pub jnt_damping: Vec<f64>,
    /// Solver reference parameters for joint limits [timeconst, dampratio].
    /// Controls how stiffly/softly limits are enforced.
    /// Default: [0.02, 1.0] (MuJoCo defaults)
    pub jnt_solref: Vec<[f64; 2]>,
    /// Solver impedance parameters for joint limits [d0, d_width, width, midpoint, power].
    /// Default: [0.9, 0.95, 0.001, 0.5, 2.0] (MuJoCo defaults)
    pub jnt_solimp: Vec<[f64; 5]>,
    /// Optional joint names.
    pub jnt_name: Vec<Option<String>>,
    /// Visualization group (0–5) for each joint. Used by renderers for group-based filtering.
    pub jnt_group: Vec<i32>,
    /// Per-joint flag: if true, gravcomp routes through `qfrc_actuator`, not
    /// `qfrc_passive`: with no actuator, or actuation disabled, it reaches
    /// neither, as MuJoCo's. Parsed from `<joint actuatorgravcomp="true"/>`.
    pub jnt_actgravcomp: Vec<bool>,
    /// Whether the joint's actuator force is limited (MuJoCo's
    /// `jnt_actfrclimited`): the actuation's last pass clips its first dof's
    /// `qfrc_actuator`, the actuators' forces and the gravity compensation
    /// summed, to [`Self::jnt_actfrcrange`]. MuJoCo's compiler limits no
    /// ball or free joint. A model built in code may leave it empty: no
    /// joint is limited.
    pub jnt_actfrclimited: Vec<bool>,
    /// The joint's actuator force range (lower, upper), read where
    /// [`Self::jnt_actfrclimited`]: from MJCF as written, `(0, 0)` when none,
    /// as MuJoCo stores it.
    pub jnt_actfrcrange: Vec<(f64, f64)>,
    /// Joint limit activation margin. Constraint activated when dist < margin.
    /// MuJoCo ref: `m->jnt_margin[i]` in `mj_instantiateLimit()`.
    pub jnt_margin: Vec<f64>,

    // ==================== DOFs (indexed by dof_id) ====================
    /// Body for this DOF.
    pub dof_body: Vec<usize>,
    /// Joint for this DOF.
    pub dof_jnt: Vec<usize>,
    /// Parent DOF in kinematic tree (None for root DOF).
    pub dof_parent: Vec<Option<usize>>,
    /// Armature inertia (motor rotor inertia) for this DOF: its joint's
    /// armature, in each of the joint's DOFs. MuJoCo's only armature field
    /// for a joint (`dof_armature`); the mass matrix adds it to its diagonal.
    pub dof_armature: Vec<f64>,
    /// Damping coefficient for this DOF.
    pub dof_damping: Vec<f64>,
    /// Friction loss (dry friction) for this DOF.
    /// Applied via solver constraint rows with Huber-type cost (§29).
    pub dof_frictionloss: Vec<f64>,
    /// Per-DOF solver reference parameters for friction loss [timeconst, dampratio].
    /// Resolved at compile time from joint solreffriction → default chain → DEFAULT_SOLREF.
    pub dof_solref: Vec<[f64; 2]>,
    /// Per-DOF solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    /// Resolved at compile time from joint solimpfriction → default chain → DEFAULT_SOLIMP.
    pub dof_solimp: Vec<[f64; 5]>,
    /// Per-DOF inverse weight for diagonal approximation (length `nv`).
    /// Selects translational or rotational component of `body_invweight0`
    /// based on joint type and DOF offset.
    /// MuJoCo ref: `setInertia()` in `engine_setconst.c`.
    pub dof_invweight0: Vec<f64>,

    // ==================== Simple bodies and dof–dof patterns (derived) ====================
    // [`Self::compute_simple_bodies`] and [`Self::compute_dof_patterns`].
    /// Whether each body's inertial frame is its frame or has its orientation
    /// (length `nbody`; MuJoCo `body_sameframe`).
    pub body_sameframe: Vec<SameFrame>,
    /// Whether each geom's frame is its body's frame or inertial frame
    /// (length `ngeom`; MuJoCo `geom_sameframe`).
    pub geom_sameframe: Vec<SameFrame>,
    /// Whether each site's frame is its body's frame or inertial frame
    /// (length `nsite`; MuJoCo `site_sameframe`).
    pub site_sameframe: Vec<SameFrame>,
    /// 0 for a body that is not simple; 2 for a simple body whose joints are
    /// all slides; 1 for another simple body (length `nbody`; MuJoCo
    /// `body_simple`).
    pub body_simple: Vec<u8>,
    /// Per dof: 0 if its body is not simple, else the number of dofs from it
    /// to the next dof of a body that is not (length `nv`; MuJoCo
    /// `dof_simplenum`).
    pub dof_simplenum: Vec<usize>,
    /// Each dof's mass-matrix diagonal at `qpos0`, its armature plus
    /// `cdof · (crb · cdof)` (length `nv`; MuJoCo `dof_M0`, made by
    /// [`Self::compute_dof_m0`]): a simple dof's row of the mass matrix. An
    /// edit of the masses, inertias, `dof_armature`, body poses, `qpos0` or
    /// joint axes leaves it as it was until it is made again, as
    /// [`Self::recompute_derived`] does; a model with simple dofs must have it.
    pub dof_M0: Vec<f64>,
    /// Entries per row of the mass matrix's lower triangle as MuJoCo stores
    /// it, a simple dof's row holding only its diagonal (length `nv`):
    /// `Data::qH`'s layout.
    pub M_rownnz: Vec<usize>,
    /// Start of each row in `M_colind` (length `nv`).
    pub M_rowadr: Vec<usize>,
    /// Columns of each row, ascending, the diagonal last.
    pub M_colind: Vec<usize>,
    /// Entries per row of the pattern holding every pair of dofs on one
    /// branch, both triangles (length `nv`): `Data::qLU`'s layout.
    pub D_rownnz: Vec<usize>,
    /// Start of each row in `D_colind` (length `nv`).
    pub D_rowadr: Vec<usize>,
    /// Position of each row's diagonal within the row (length `nv`).
    pub D_diag: Vec<usize>,
    /// Columns of each row, ascending.
    pub D_colind: Vec<usize>,

    // ==================== Geoms (indexed by geom_id) ====================
    /// Geometry type.
    pub geom_type: Vec<GeomType>,
    /// Parent body.
    pub geom_body: Vec<usize>,
    /// Position in body frame.
    pub geom_pos: Vec<Vector3<f64>>,
    /// Orientation in body frame.
    pub geom_quat: Vec<UnitQuaternion<f64>>,
    /// Type-specific size parameters [size0, size1, size2].
    pub geom_size: Vec<Vector3<f64>>,
    /// Friction coefficients [sliding, torsional, rolling].
    pub geom_friction: Vec<Vector3<f64>>,
    /// Contact dimensionality (1=frictionless, 3=sliding, 4=+torsional, 6=+rolling).
    pub geom_condim: Vec<i32>,
    /// Contact type bitmask. The bodies' hierarchies read it
    /// ([`Self::compute_body_bvhs`]).
    pub geom_contype: Vec<u32>,
    /// Contact affinity bitmask.
    pub geom_conaffinity: Vec<u32>,
    /// Contact margin (distance at which contact becomes active).
    pub geom_margin: Vec<f64>,
    /// Contact gap (minimum allowed separation).
    pub geom_gap: Vec<f64>,
    /// Contact priority. When priorities differ, higher-priority geom's params win.
    pub geom_priority: Vec<i32>,
    /// Solver mixing weight for contact parameter combination (default 1.0).
    pub geom_solmix: Vec<f64>,
    /// Solver impedance parameters [d0, dwidth, width, midpoint, power].
    /// Controls constraint softness and behavior.
    pub geom_solimp: Vec<[f64; 5]>,
    /// Solver reference parameters [timeconst, dampratio] or [d, dmin].
    /// Controls constraint dynamics.
    pub geom_solref: Vec<[f64; 2]>,
    /// Fluid interaction data per geom (12 elements, matching MuJoCo's `geom_fluid`).
    /// Layout: `[interaction_coef, C_blunt, C_slender, C_ang, C_K, C_M,
    ///           virtual_mass[3], virtual_inertia[3]]`.
    pub geom_fluid: Vec<[f64; 12]>,
    /// Optional geom names.
    pub geom_name: Vec<Option<String>>,
    /// The radius of a sphere about each geom's origin that holds the geom,
    /// MuJoCo's `mjModel.geom_rbound` ([`Model::compute_geom_bounding_radii`]).
    /// The broadphase's bounding-sphere filters read it.
    pub geom_rbound: Vec<f64>,
    /// Pre-computed local-frame AABB for each geom: `(center_offset, half_extents)`.
    ///
    /// `center_offset` is the AABB center relative to the geom frame origin.
    /// For primitives centered at their origin, this is `(0,0,0)`.
    /// For meshes, this is the mesh AABB center (may be non-zero). A plane's
    /// is the half-space below it, to [`MAX_VAL`](crate::MAX_VAL) each way;
    /// a height field's is from its size, its base to its top.
    ///
    /// The midphase tests a pair of leaf geoms by these boxes, and each
    /// body's hierarchy bounds its geoms' ([`Model::compute_body_bvhs`]).
    ///
    /// Matches MuJoCo's `mjModel.geom_aabb`.
    pub geom_aabb: Vec<[f64; 6]>,
    /// Each body's margin: the largest of its geoms' `geom_margin`, 0
    /// without geoms (MuJoCo's `mjModel.body_margin`). The midphase widens
    /// the test of two bodies' inner boxes by theirs.
    pub body_margin: Vec<f64>,
    /// The first node of each body's bounding-volume hierarchy in the `bvh_*`
    /// fields, `None` for a body none of whose geoms collides (MuJoCo's
    /// `mjModel.body_bvhadr`, -1 there) ([`Model::compute_body_bvhs`]).
    pub body_bvhadr: Vec<Option<usize>>,
    /// The number of nodes in each body's hierarchy (MuJoCo's
    /// `mjModel.body_bvhnum`).
    pub body_bvhnum: Vec<usize>,
    /// Each body hierarchy node's box in its body's inertial frame, then
    /// each mesh hierarchy node's in its mesh's frame, `[cx, cy, cz, hx, hy,
    /// hz]`, its centre then its half-sizes (MuJoCo's `mjModel.bvh_aabb`); a
    /// flex's nodes, after them, have theirs in `Data::bvh_aabb_dyn`.
    pub bvh_aabb: Vec<[f64; 6]>,
    /// Each node's two children, numbered within its hierarchy from the
    /// root, 0; a leaf has none (MuJoCo's `mjModel.bvh_child`, -1 there).
    pub bvh_child: Vec<[Option<usize>; 2]>,
    /// A body leaf's geom, a mesh leaf's face numbered within its mesh, or a
    /// flex leaf's element numbered within its flex; `None` for an inner
    /// node (MuJoCo's `mjModel.bvh_nodeid`).
    pub bvh_nodeid: Vec<Option<usize>>,
    /// Each node's depth, 0 at its hierarchy's root (MuJoCo's
    /// `mjModel.bvh_depth`).
    pub bvh_depth: Vec<usize>,
    /// The first node of each flex's hierarchy in the `bvh_*` fields, after
    /// every body's and mesh's (MuJoCo's `mjModel.flex_bvhadr`), `None` for a
    /// flex with no active element, which MuJoCo's compiler does not take
    /// (registry `D-FLEX-NO-ACTIVE`) ([`Model::compute_flex_bvhs`]).
    pub flex_bvhadr: Vec<Option<usize>>,
    /// The number of nodes in each flex's hierarchy (MuJoCo's
    /// `mjModel.flex_bvhnum`).
    pub flex_bvhnum: Vec<usize>,
    /// The nodes with a box in `bvh_aabb`, the bodies' and the meshes'
    /// (MuJoCo's `nbvhstatic`).
    pub nbvhstatic: usize,
    /// The flexes' nodes, which follow the meshes' (MuJoCo's `nbvhdynamic`).
    pub nbvhdynamic: usize,
    /// Mesh index for each geom (MuJoCo's `geom_dataid`): a mesh geom's
    /// mesh, and an SDF geom's where it names one, whose box bounds it
    /// ([`Model::compute_geom_bounding_radii`]); a primitive fitted to the
    /// mesh it names, which is bounded and collides as its type, except
    /// that an ellipsoid on a plane, fitted to a mesh with no hull, also
    /// takes up to two of the mesh's vertices as contacts, as MuJoCo 3.5.0's
    /// `mjc_PlaneConvex` takes them (`engine_collision_convex.c:1074-1104`);
    /// `None` for any other geom. Length: ngeom.
    pub geom_mesh: Vec<Option<usize>>,
    /// Hfield index for each geom (`None` if not an hfield geom).
    /// Length: ngeom. Only geoms with `geom_type == GeomType::Hfield` have `Some(hfield_id)`.
    pub geom_hfield: Vec<Option<usize>>,
    /// Shape index for each geom: `None` but for an SDF geom given a shape of
    /// its own (one loaded from MJCF has none; its field is its mesh's octree).
    /// Length: ngeom. Only geoms with `geom_type == GeomType::Sdf` have `Some(shape_id)`.
    pub geom_shape: Vec<Option<usize>>,
    /// Visualization group (0–5) for each geom. Used by renderers for group-based filtering.
    pub geom_group: Vec<i32>,
    /// RGBA color per geom [r, g, b, a]. Default: [0.5, 0.5, 0.5, 1.0].
    pub geom_rgba: Vec<[f64; 4]>,
    /// The material each geom takes (MuJoCo's `geom_matid`), an index of
    /// `mat_rgba`, `None` for none; a ray cast reads its alpha in place of
    /// the geom's (`ray_eliminate`, `engine_ray.c:76-83`). Of length ngeom,
    /// or empty in a model built in code that gives no geom a material
    /// (`None` everywhere).
    pub geom_matid: Vec<Option<usize>>,
    /// Each material's RGBA (MuJoCo's `mat_rgba`), of which a ray cast reads
    /// the alpha of a geom's material. Length: the materials'.
    pub mat_rgba: Vec<[f64; 4]>,

    // ==================== Flex Bodies ====================
    // --- Per-flex arrays (length nflex) ---
    /// Name, `None` when unnamed (MuJoCo 3.5.0 names no unnamed flex). An
    /// edge equality flags a flex by it ([`Self::flex_edgeequality`]); a
    /// model built in code may leave it empty.
    pub flex_name: Vec<Option<String>>,
    /// Dimensionality: 1 (cable), 2 (shell), 3 (solid).
    pub flex_dim: Vec<usize>,
    /// First vertex index in flexvert_* arrays.
    pub flex_vertadr: Vec<usize>,
    /// Number of vertices in this flex.
    pub flex_vertnum: Vec<usize>,
    /// First edge index in flexedge_* arrays.
    pub flex_edgeadr: Vec<usize>,
    /// Number of edges in this flex.
    pub flex_edgenum: Vec<usize>,
    /// First element index in flexelem_* arrays.
    pub flex_elemadr: Vec<usize>,
    /// Number of elements in this flex.
    pub flex_elemnum: Vec<usize>,
    /// Per-flex material: Young's modulus (Pa).
    pub flex_young: Vec<f64>,
    /// Per-flex material: Poisson's ratio (0–0.5).
    pub flex_poisson: Vec<f64>,
    /// Per-flex material: damping coefficient.
    pub flex_damping: Vec<f64>,
    /// Per-flex material: thickness (for dim=2 shells).
    pub flex_thickness: Vec<f64>,
    /// Per-flex: contact friction coefficients (tangential, torsional, rolling).
    pub flex_friction: Vec<Vector3<f64>>,
    /// Per-flex: contact solver reference [timeconst, dampratio].
    pub flex_solref: Vec<[f64; 2]>,
    /// Per-flex: contact solver impedance.
    pub flex_solimp: Vec<[f64; 5]>,
    /// Per-flex: contact condim, 1 to 6 from sim-mjcf, which refuses any
    /// other (a model built in code may hold any value: ledger L385).
    pub flex_condim: Vec<i32>,
    /// Per-flex: contact collision margin for broadphase expansion.
    pub flex_margin: Vec<f64>,
    /// Per-flex: contact gap (buffer zone within margin).
    pub flex_gap: Vec<f64>,
    /// Per-flex: its vertices' radius and its elements' half-thickness
    /// (MuJoCo's `mjModel.flex_radius`).
    pub flex_radius: Vec<f64>,
    /// Per-flex: contact priority (default 0).
    pub flex_priority: Vec<i32>,
    /// Per-flex: solver mixing weight (default 1.0).
    pub flex_solmix: Vec<f64>,
    /// Per-flex: collision type bitmask (default 1). Used for flex-rigid and
    /// flex-flex bitmask filtering per MuJoCo `filterBitmask()` protocol.
    pub flex_contype: Vec<u32>,
    /// Per-flex: collision affinity bitmask (default 1). See `flex_contype`.
    pub flex_conaffinity: Vec<u32>,
    /// Per-flex: self-collision enabled (`selfcollide != "none"`).
    /// MuJoCo gates self-collision behind THREE conjunctive conditions:
    ///   1. `!flex_rigid[f]` — rigid flexes skip entirely
    ///   2. `(flex_contype[f] & flex_conaffinity[f]) != 0` — self-bitmask check
    ///   3. `flex_selfcollide[f]` — dedicated flag
    ///
    /// Both `internal` and `selfcollide` are gated behind conditions 1+2.
    pub flex_selfcollide: Vec<FlexSelfCollide>,
    /// Per-flex: internal collision flag (MuJoCo's default false). When true,
    /// each element meets the vertices of its pairs (`flex_evpair`) and a
    /// tetrahedron's faces their opposite vertices (`mj_collideFlexInternal`).
    pub flex_internal: Vec<bool>,
    /// Per-flex: number of active element layers (MuJoCo's default 1): a
    /// dim-3 element is active while its layer, its distance from the
    /// border, is below it (`mj_isElemActive`); only an active element is
    /// in the flex's hierarchy ([`Model::compute_flex_bvhs`]).
    pub flex_activelayers: Vec<i32>,
    /// Per-flex: passive contact flag (MuJoCo's default false). When true,
    /// flex contacts generate passive forces only (no constraint solver
    /// involvement; MuJoCo's `mj_nc` and `mj_contactPassive`):
    /// [`Contact::is_passive`](crate::types::Contact::is_passive).
    pub flex_passive: Vec<bool>,
    /// Per-flex: passive edge spring stiffness (from `<edge stiffness="..."/>`).
    /// Used in passive force path (spring-damper), not constraint solver.
    pub flex_edgestiffness: Vec<f64>,
    /// Per-flex: passive edge damping coefficient (from `<edge damping="..."/>`).
    /// Used in passive force path (spring-damper), not constraint solver.
    pub flex_edgedamping: Vec<f64>,
    /// Per-flex: whether a flex equality names the flex, by its name, as
    /// MuJoCo 3.5.0's compiler compares them (`flex_edgeequality`,
    /// `user_model.cc:3432-3446`): one on an unnamed flex flags every
    /// unnamed flex. A flagged flex's edge Jacobians are made; the rows are
    /// the bound flex's (`eq_obj1id`) alone. Derived by
    /// [`Self::compute_invweight0`].
    pub flex_edgeequality: Vec<bool>,
    /// Per-flex: bending stiffness (passive spring, N·m/rad), read by the
    /// Bridson bending. Derived from Young's modulus, thickness, and Poisson
    /// ratio for a dim-2 flex that bends: D = E·t³ / (12·(1−ν²))
    /// (Kirchhoff-Love plate theory); 0 for any other flex.
    pub flex_bend_stiffness: Vec<f64>,
    /// Per-flex: bending damping (passive damper, N·m·s/rad).
    /// Proportional damping: b = damping × k_bend.
    pub flex_bend_damping: Vec<f64>,
    /// Visualization group (0–5) for each flex. Used by renderers for group-based filtering.
    pub flex_group: Vec<i32>,
    /// Per-flex: true if ALL vertices have invmass == 0 (entire flex is rigid).
    /// Pre-computed at build time. Used as gate condition 1 in self-collision
    /// dispatch and as outer-loop skip in passive force computation.
    pub flex_rigid: Vec<bool>,
    /// Per-flex: bending model type (Cotangent or Bridson). Default: Cotangent.
    /// Length `nflex`.
    pub flex_bending_type: Vec<FlexBendingType>,

    // --- Per-vertex arrays (length nflexvert) ---
    /// Start index in qpos for this vertex (3 consecutive DOFs).
    pub flexvert_qposadr: Vec<usize>,
    /// Start index in qvel for this vertex (3 consecutive DOFs).
    pub flexvert_dofadr: Vec<usize>,
    /// Vertex mass (kg).
    pub flexvert_mass: Vec<f64>,
    /// Inverse mass (0 for pinned vertices).
    pub flexvert_invmass: Vec<f64>,
    /// Which flex object this vertex belongs to (for material lookup).
    pub flexvert_flexid: Vec<usize>,
    /// Body ID for this vertex. Each flex vertex has a dedicated body created
    /// by `process_flex_bodies()`. The body's FK gives the vertex world position.
    /// Used by `mj_flex()` to populate `flexvert_xpos`.
    pub flexvert_bodyid: Vec<usize>,

    // --- Per-edge arrays (length nflexedge) ---
    /// Edge connectivity: vertex index pair [v0, v1].
    pub flexedge_vert: Vec<[usize; 2]>,
    /// Rest length of each edge.
    pub flexedge_length0: Vec<f64>,
    /// Effective cross-section area per edge (m²). Precomputed during build():
    /// dim=1: π * radius², dim=2: thickness * dual_edge_len, dim=3: vol^{2/3} / L.
    pub flexedge_crosssection: Vec<f64>,
    /// Which flex object this edge belongs to.
    pub flexedge_flexid: Vec<usize>,
    /// Per-edge: true if BOTH endpoint vertices have invmass == 0.
    /// Pre-computed at build time. Rigid edges are skipped in passive force loops.
    pub flexedge_rigid: Vec<bool>,
    /// Per-edge: inverse weight at `qpos0`, the diagonal approximation of
    /// the edge's constraint row (MuJoCo's `flexedge_invweight0`,
    /// `engine_setconst.c:716-750`). Derived by [`Self::compute_invweight0`].
    pub flexedge_invweight0: Vec<f64>,
    /// Per-edge flap vertices, the diamond stencil of a dim-2 flex (MuJoCo's
    /// `flex_edgeflap`): `[0]` is the vertex opposite the edge in the first
    /// triangle holding it, `[1]` the one in the last other triangle, -1 on a
    /// boundary edge. `[-1, -1]` on every edge of a flex of dim 1 or 3, or of
    /// one that does not bend (MuJoCo stores flaps for `elastic2d` bend or
    /// both only, `user_model.cc:3504-3510`).
    /// Length `nflexedge`.
    pub flexedge_flap: Vec<[i32; 2]>,
    /// Per-edge cotangent bending coefficients (Wardetzky/Garg cotangent Laplacian).
    /// Layout: 17 f64 per edge, flat — `flex_bending[17*e + 4*i + j]` for the
    /// 4x4 stiffness matrix, `flex_bending[17*e + 16]` for the Garg curved
    /// reference coefficient. Zero for boundary edges, for a flex that does
    /// not bend or is not dim 2, and without a Young's modulus.
    /// Length `17 * nflexedge`.
    pub flex_bending: Vec<f64>,

    // --- Sparse edge Jacobian CSR structure (computed at build time) ---
    /// Number of non-zero entries per edge Jacobian row. Length `nflexedge`.
    /// For free vertices: rownnz = dofnum(b1) + dofnum(b2).
    /// For pinned vertex: rownnz = dofnum(non_pinned_body).
    /// For both pinned: rownnz = 0.
    pub flexedge_J_rownnz: Vec<usize>,
    /// Start index in colind/J arrays for each edge. Length `nflexedge`.
    /// rowadr\[0\] = 0, rowadr\[e\] = rowadr\[e-1\] + rownnz\[e-1\].
    pub flexedge_J_rowadr: Vec<usize>,
    /// DOF column indices for non-zero entries. Length `total_nnz`.
    /// Contains the DOF indices for each endpoint body, in order:
    /// [dofs_of_body(v0), dofs_of_body(v1)].
    pub flexedge_J_colind: Vec<usize>,

    // --- Per-element arrays (length nflexelem) ---
    /// Element connectivity: vertex indices. Length varies by dim:
    /// dim=1: 2 (edge), dim=2: 3 (triangle), dim=3: 4 (tetrahedron).
    /// Stored as flat `Vec<usize>` with flexelem_dataadr/datanum for indexing.
    pub flexelem_data: Vec<usize>,
    /// Start index in flexelem_data for this element.
    pub flexelem_dataadr: Vec<usize>,
    /// Number of vertex indices per element (2, 3, or 4).
    pub flexelem_datanum: Vec<usize>,
    /// Rest volume of each element, unsigned (dim=3 only, topology data for
    /// future SVK).
    pub flexelem_volume0: Vec<f64>,
    /// Which flex object this element belongs to.
    pub flexelem_flexid: Vec<usize>,
    /// Each element's layer: its distance from its flex's border, in
    /// elements sharing a face, 0 on the border and for every element of a
    /// flex of dim below 3 (MuJoCo's `mjModel.flex_elemlayer`, its compiler
    /// `user_mesh.cc:4613-4642`) ([`Model::compute_flex_topology`]).
    pub flex_elemlayer: Vec<usize>,
    /// The element–vertex pairs of the flexes of dim 1 and 2, each numbered
    /// within its flex: where two elements sharing a fragment (a cable's
    /// vertex, a cloth's edge) have one on the border, each one's vertex off
    /// the fragment with the other element (MuJoCo's `mjModel.flex_evpair`,
    /// `user_mesh.cc:4644-4670`), which internal collision tests
    /// ([`Model::compute_flex_topology`]).
    pub flex_evpair: Vec<[usize; 2]>,
    /// Each flex's first pair in `flex_evpair` (MuJoCo's
    /// `mjModel.flex_evpairadr`, -1 there for none).
    pub flex_evpairadr: Vec<usize>,
    /// Each flex's number of pairs (MuJoCo's `mjModel.flex_evpairnum`).
    pub flex_evpairnum: Vec<usize>,

    // --- Per-hinge arrays (bending topology, length nflexhinge) ---
    // A hinge is an edge of a dim-2 flex whose flap has both vertices, in
    // edge order; a flex of dim 1 or 3, or one that does not bend, has none.
    /// Hinge vertex indices: [v_e0, v_e1, v_opp_a, v_opp_b] where (v_e0, v_e1)
    /// is the shared edge and v_opp_a, v_opp_b are opposite vertices.
    pub flexhinge_vert: Vec<[usize; 4]>,
    /// Rest dihedral angle (radians).
    pub flexhinge_angle0: Vec<f64>,
    /// Which flex object this hinge belongs to.
    pub flexhinge_flexid: Vec<usize>,

    // ==================== Meshes (indexed by mesh_id) ====================
    /// Number of mesh assets.
    pub nmesh: usize,
    /// Mesh names (for lookup by name).
    pub mesh_name: Vec<String>,
    /// Triangle mesh data with prebuilt BVH.
    /// `Arc` for cheap cloning (multiple geoms can reference the same mesh asset).
    pub mesh_data: Vec<Arc<TriangleMeshData>>,
    /// The first node of each mesh's bounding-volume hierarchy over its
    /// faces in the `bvh_*` fields, after every body's (MuJoCo's
    /// `mjModel.mesh_bvhadr`), `None` for a mesh with no face
    /// ([`Model::compute_body_bvhs`]). A mesh's ray descends it.
    pub mesh_bvhadr: Vec<Option<usize>>,
    /// The number of nodes in each mesh's hierarchy (MuJoCo's
    /// `mjModel.mesh_bvhnum`).
    pub mesh_bvhnum: Vec<usize>,

    // ==================== Height Fields (indexed by hfield_id) ====================
    /// Number of height field assets.
    pub nhfield: usize,
    /// Height field names (for lookup by name).
    pub hfield_name: Vec<String>,
    /// Height field terrain data: each height MuJoCo's normalised elevation
    /// times `hfield_size[2]`, the field's lowest Y row first. A field set by
    /// hand whose heights pass
    /// `hfield_size[2]` makes no contact above it: the collision's box tests
    /// take `hfield_size[2]` as the field's top, as MuJoCo 3.5.0's do. A ray
    /// reads it as [`crate::raycast_scene`] says.
    pub hfield_data: Vec<Arc<HeightFieldData>>,
    /// Original MuJoCo size `[x, y, z_top, z_bottom]` for centering offset at collision time.
    pub hfield_size: Vec<[f64; 4]>,

    // ==================== Shapes (indexed by shape_id) ====================
    /// Number of physics shape assets.
    pub nshape: usize,
    /// Physics shape data (trait objects wrapping SDF grids with shape-specific metadata).
    /// `Arc` for cheap cloning (multiple geoms can reference the same shape asset).
    pub shape_data: Vec<Arc<dyn PhysicsShape>>,

    // ==================== Sites (indexed by site_id) ====================
    /// Parent body for each site.
    pub site_body: Vec<usize>,
    /// Site geometry type (a touch sensor's zone, and for visualization).
    pub site_type: Vec<GeomType>,
    /// Site position in body frame.
    pub site_pos: Vec<Vector3<f64>>,
    /// Site orientation in body frame.
    pub site_quat: Vec<UnitQuaternion<f64>>,
    /// Site size (a touch sensor's zone, and for visualization).
    pub site_size: Vec<Vector3<f64>>,
    /// Optional site names.
    pub site_name: Vec<Option<String>>,
    /// Visualization group (0–5) for each site. Used by renderers for group-based filtering.
    pub site_group: Vec<i32>,
    /// RGBA color per site [r, g, b, a]. Default: [0.5, 0.5, 0.5, 1.0].
    pub site_rgba: Vec<[f64; 4]>,

    // ==================== Sensors (indexed by sensor_id) ====================
    /// Number of sensors.
    pub nsensor: usize,
    /// Number of sensor data elements (sum of all sensor dims).
    pub nsensordata: usize,
    /// Sensor type.
    pub sensor_type: Vec<MjSensorType>,
    /// Sensor data type (position/velocity/acceleration dependent).
    pub sensor_datatype: Vec<MjSensorDataType>,
    /// Object type the sensor is attached to.
    pub sensor_objtype: Vec<MjObjectType>,
    /// Object ID the sensor is attached to (body/joint/site/geom id), or
    /// `usize::MAX` for none (a clock; a user sensor naming no object), where
    /// MuJoCo 3.5.0 holds -1.
    pub sensor_objid: Vec<usize>,
    /// Reference object type (for relative sensors).
    pub sensor_reftype: Vec<MjObjectType>,
    /// Reference object ID, or `usize::MAX` for none, where MuJoCo 3.5.0
    /// holds -1.
    pub sensor_refid: Vec<usize>,
    /// Start address in sensordata array.
    pub sensor_adr: Vec<usize>,
    /// Number of data elements for this sensor.
    pub sensor_dim: Vec<usize>,
    /// Noise standard deviation (0 = no noise).
    pub sensor_noise: Vec<f64>,
    /// Cutoff for sensor value (0 = no cutoff).
    pub sensor_cutoff: Vec<f64>,
    /// Optional sensor names.
    pub sensor_name: Vec<Option<String>>,

    /// History sample count per sensor (length `nsensor`).
    /// MuJoCo: `sensor_history[2*i + 0]`.  Default: 0 (no history).
    /// Signed to match MuJoCo — accepts negative values (treated as no history).
    pub sensor_nsample: Vec<i32>,

    /// Interpolation type per sensor (length `nsensor`).
    /// MuJoCo: `sensor_history[2*i + 1]` as int 0/1/2.  Default: Zoh.
    pub sensor_interp: Vec<InterpolationType>,

    /// Cumulative offset into `Data.history` per sensor (length `nsensor`).
    /// MuJoCo: `sensor_historyadr`.  Equals -1 when `nsample <= 0`.
    /// Offsets start after actuator history (sensors are allocated after actuators).
    pub sensor_historyadr: Vec<i32>,

    /// Time delay per sensor in seconds (length `nsensor`).
    /// MuJoCo: `sensor_delay`.  Default: 0.0.  Present for all sensors.
    /// A sensor with a buffer and a delay above 0 reads its buffer at
    /// `time - delay` instead of being computed. `try_make_data` and
    /// `try_reset` refuse a user or plugin sensor with a buffer and a delay.
    pub sensor_delay: Vec<f64>,

    /// Sampling interval per sensor: `(period, phase)` (length `nsensor`).
    /// MuJoCo: `sensor_interval[2*i]` = period, `sensor_interval[2*i+1]` = phase.
    /// With a buffer and `period > 0`, the sensor is computed once a period
    /// and read from its buffer between. A reset records `phase` (or
    /// `-period` when `phase` is 0) as its last tick, so it is first computed
    /// one period after that (MuJoCo `_resetData`, `engine_io.c:1404`).
    /// sim-mjcf reads `interval="period [phase]"` as MuJoCo 3.5.0 reads it,
    /// the phase 0 when one value is written (Rigid-loading L48).
    pub sensor_interval: Vec<(f64, f64)>,

    // ==================== Actuators (indexed by actuator_id) ====================
    /// Transmission type (Joint, Tendon, Site).
    pub actuator_trntype: Vec<ActuatorTransmission>,
    /// Dynamics type (None, Filter, Integrator, Muscle).
    pub actuator_dyntype: Vec<ActuatorDynamics>,
    /// Transmission target ID (joint/tendon/site). Second slot is refsite for
    /// site transmissions, `usize::MAX` when unused.
    pub actuator_trnid: Vec<[usize; 2]>,
    /// Transmission gear ratio (6D: [tx ty tz rx ry rz]).
    pub actuator_gear: Vec<[f64; 6]>,
    /// Whether the forward pass clamps each actuator's control to its
    /// `actuator_ctrlrange` (MuJoCo's `actuator_ctrllimited`). One per
    /// actuator, pushed with its range: [`Self::check_ranges`] checks no range
    /// without its flag, and [`Self::actuator_ctrl_bounds`] panics where the
    /// flag is missing.
    pub actuator_ctrllimited: Vec<bool>,
    /// Each actuator's control range `(min, max)`, as MuJoCo's compiler stores
    /// it: the range written (or its class's, or the one inherited), limited
    /// or not, `(0, 0)` where none. Its clamp: [`Self::actuator_ctrl_bounds`].
    pub actuator_ctrlrange: Vec<(f64, f64)>,
    /// Whether the forward pass clamps each actuator's force to its
    /// `actuator_forcerange` (MuJoCo's `actuator_forcelimited`). One per
    /// actuator, pushed with its range: [`Self::check_ranges`] checks no range
    /// without its flag, and [`Self::actuator_force_bounds`] panics where the
    /// flag is missing.
    pub actuator_forcelimited: Vec<bool>,
    /// Each actuator's force range `(min, max)`, stored as the control range
    /// is. Its clamp: [`Self::actuator_force_bounds`].
    pub actuator_forcerange: Vec<(f64, f64)>,
    /// Optional actuator names.
    pub actuator_name: Vec<Option<String>>,
    /// Start index in act array for each actuator's activation states; `None`
    /// for an actuator with none, where MuJoCo 3.5.0 stores −1
    /// (`user_model.cc:3755`).
    pub actuator_act_adr: Vec<Option<usize>>,
    /// Number of activation states per actuator (0 for None dynamics, 1 for Filter/Integrator/Muscle).
    pub actuator_act_num: Vec<usize>,
    /// Gain type per actuator — dispatches force gain computation.
    pub actuator_gaintype: Vec<GainType>,
    /// Bias type per actuator — dispatches force bias computation.
    pub actuator_biastype: Vec<BiasType>,

    /// Dynamics parameters per actuator (10 elements each, MuJoCo parity).
    /// For Muscle: [tau_act, tau_deact, tausmooth, 0, 0, 0, 0, 0, 0, 0].
    /// Default: [0.01, 0.04, 0.0, ...]. For Filter: [tau, 0, ...].
    /// Elements 3–9 are reserved (zero-initialized).
    pub actuator_dynprm: Vec<[f64; 10]>,

    /// Gain parameters per actuator (9 elements each).
    /// For Muscle: [range0, range1, force, scale, lmin, lmax, vmax, fpmax, fvmax].
    /// Default: [0.75, 1.05, -1.0, 200.0, 0.5, 1.6, 1.5, 1.3, 1.2].
    /// For other types: [gain, 0, ...] (gain multiplier, index 0 only).
    pub actuator_gainprm: Vec<[f64; 9]>,

    /// Bias parameters per actuator (9 elements each).
    /// For Muscle: same layout as gainprm (shared parameter set in MuJoCo).
    /// For other types: [bias0, bias1, bias2, 0, ...] (constant + length + velocity).
    pub actuator_biasprm: Vec<[f64; 9]>,

    /// Actuator length range [min, max] — the transmission length extremes.
    /// For tendon-transmission muscles: computed from tendon length at joint limits.
    /// Used to normalize muscle length: L = range0 + (len - lengthrange0) / L0.
    pub actuator_lengthrange: Vec<(f64, f64)>,

    /// Acceleration produced by unit actuator force (scalar, per actuator).
    /// Used for auto-computing F0 when `force < 0`: F0 = scale / acc0.
    /// Computed at model build time from M^{-1} and the transmission Jacobian.
    pub actuator_acc0: Vec<f64>,

    /// Whether activation clamping is enabled for each actuator.
    /// When true, activation is clamped to `actuator_actrange` after integration.
    /// MuJoCo reference: `m->actuator_actlimited[i]`.
    pub actuator_actlimited: Vec<bool>,
    /// Activation clamping range (min, max) per actuator, stored as the control
    /// range is (sim-mjcf gives a Hill or Millard muscle whose `actlimited` is
    /// unwritten or `auto` and whose `actrange` is unwritten or `0 0` the range
    /// `(0, 1)`, limited: CortenForge's).
    /// Only enforced when `actuator_actlimited[i]` is true.
    /// MuJoCo reference: `m->actuator_actrange[2*i]`, `m->actuator_actrange[2*i+1]`.
    pub actuator_actrange: Vec<(f64, f64)>,
    /// Whether to use predicted next-step activation for force computation.
    /// When true, force at time t uses act(t+h) instead of act(t), removing
    /// the one-timestep delay between control input and force response.
    /// MuJoCo reference: `m->actuator_actearly[i]`.
    pub actuator_actearly: Vec<bool>,

    /// Crank rod length for slider-crank transmissions.
    /// Only meaningful for `ActuatorTransmission::SliderCrank`.
    /// MuJoCo reference: `m->actuator_cranklength[i]`.
    pub actuator_cranklength: Vec<f64>,

    /// History sample count per actuator (length `nu`).
    /// MuJoCo: `actuator_history[2*i + 0]`.  Default: 0 (no history).
    /// Signed to match MuJoCo — accepts negative values (treated as no history).
    pub actuator_nsample: Vec<i32>,

    /// Interpolation type per actuator (length `nu`).
    /// MuJoCo: `actuator_history[2*i + 1]` as int 0/1/2.  Default: Zoh.
    pub actuator_interp: Vec<InterpolationType>,

    /// Cumulative offset into `Data.history` per actuator (length `nu`).
    /// MuJoCo: `actuator_historyadr`.  Equals -1 when `nsample <= 0`.
    pub actuator_historyadr: Vec<i32>,

    /// Time delay per actuator in seconds (length `nu`).
    /// MuJoCo: `actuator_delay`.  Default: 0.0.  Present for all actuators.
    /// A non-zero delay on an actuator with a buffer makes it act on the
    /// control its buffer holds at `time - delay` (MuJoCo tests for non-zero,
    /// so a negative delay reads the newest sample).
    pub actuator_delay: Vec<f64>,

    /// Total history buffer size (actuator + sensor contributions).
    /// MuJoCo: `nhistory`.
    /// Layout: actuators first (offset 0 → actuator_total), then sensors
    /// (actuator_total → nhistory). Formula per entity: nsample * (dim + 1) + 2.
    /// [`Model::compute_history_addresses`] sets it, at most
    /// [`MAX_HISTORY`](crate::MAX_HISTORY).
    pub nhistory: usize,

    // ==================== Tendons (indexed by tendon_id) ====================
    /// Number of tendons.
    pub ntendon: usize,
    /// Number of wrap objects across all tendons.
    pub nwrap: usize,
    /// Tendon path length limits [min, max], read where `tendon_limited`. A
    /// tendon that is not limited keeps the range it was given: from MJCF, as
    /// written, `(0, 0)` when none, as MuJoCo stores it.
    pub tendon_range: Vec<(f64, f64)>,
    /// Whether tendon has length limits.
    pub tendon_limited: Vec<bool>,
    /// Whether the tendon's actuator force is limited (MuJoCo's
    /// `tendon_actfrclimited`): the forces of the actuators acting through
    /// it are scaled so that their sum lies in [`Self::tendon_actfrcrange`],
    /// before each actuator's own `actuator_forcerange`. A model built in
    /// code may leave it empty: no tendon is limited.
    pub tendon_actfrclimited: Vec<bool>,
    /// The tendon's actuator force range (lower, upper), read where
    /// [`Self::tendon_actfrclimited`]: from MJCF as written, `(0, 0)` when
    /// none.
    pub tendon_actfrcrange: Vec<(f64, f64)>,
    /// Tendon stiffness (force per unit length).
    pub tendon_stiffness: Vec<f64>,
    /// Tendon damping coefficient.
    pub tendon_damping: Vec<f64>,
    /// Tendon armature, an inertia along the tendon: MuJoCo 3.5.0's
    /// `tendon_armature`. The mass matrix gains `armature · Jᵀ·J` on its
    /// pattern (`mj_tendonArmature`) and the bias force
    /// `armature · (J̇ · qvel) · J` (`mj_tendonBias`).
    pub tendon_armature: Vec<f64>,
    /// Tendon spring rest length pair [low, high] for deadband spring.
    /// When low == high, acts as a classical spring with rest length = low.
    /// When low < high, force is zero within [low, high] (deadband).
    pub tendon_lengthspring: Vec<[f64; 2]>,
    /// Tendon length at qpos0 (precomputed reference).
    pub tendon_length0: Vec<f64>,
    /// Number of wrapping objects for this tendon.
    pub tendon_num: Vec<usize>,
    /// Start address in wrap_* arrays for this tendon's path.
    pub tendon_adr: Vec<usize>,
    /// Optional tendon names.
    pub tendon_name: Vec<Option<String>>,
    /// Tendon type: Fixed (linear coupling) or Spatial (3D path routing).
    pub tendon_type: Vec<TendonType>,
    /// Solver parameters for tendon limit constraints (2 elements per tendon).
    /// \[0\] = timeconst (>0) or -stiffness (≤0), \[1\] = dampratio or -damping.
    /// Default: \[0.02, 1.0\] (standard MuJoCo solref).
    pub tendon_solref_lim: Vec<[f64; 2]>,
    /// Impedance parameters for tendon limit constraints (5 elements per tendon).
    /// [d_min, d_max, width, midpoint, power]. Default: [0.9, 0.95, 0.001, 0.5, 2.0].
    pub tendon_solimp_lim: Vec<[f64; 5]>,
    /// Tendon limit activation margin. Constraint activated when dist < margin.
    /// Default: 0.0 (degenerates to dist < 0.0, i.e., limit-violated-only).
    /// MuJoCo ref: `m->tendon_margin[i]` in `mj_instantiateLimit()`.
    pub tendon_margin: Vec<f64>,
    /// Velocity-dependent friction loss per tendon (N).
    /// When > 0, adds a friction force opposing tendon velocity: F = -frictionloss * sign(v).
    pub tendon_frictionloss: Vec<f64>,
    /// Per-tendon solver reference parameters for friction loss [timeconst, dampratio].
    pub tendon_solref_fri: Vec<[f64; 2]>,
    /// Per-tendon solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    pub tendon_solimp_fri: Vec<[f64; 5]>,
    /// Visualization group (0–5) for each tendon. Used by renderers for group-based filtering.
    pub tendon_group: Vec<i32>,
    /// RGBA color per tendon [r, g, b, a]. Default: [0.5, 0.5, 0.5, 1.0].
    pub tendon_rgba: Vec<[f64; 4]>,
    /// Number of distinct kinematic trees each tendon's wraps reach
    /// (§16.10.1): 0 for none, else the count, which may exceed 2. Length:
    /// ntendon.
    pub tendon_treenum: Vec<usize>,
    /// Packed tree indices for two-tree tendons (§16.10.1).
    /// For tendon t: `tendon_tree[2*t]` and `tendon_tree[2*t+1]`.
    /// They hold the first and second trees in wrap order: `tendon_tree[2*t]`
    /// when `treenum >= 1`, `tendon_tree[2*t+1]` when `treenum >= 2`. Unused
    /// slots are `usize::MAX`.
    /// Length: 2 * ntendon.
    pub tendon_tree: Vec<usize>,
    /// Per-tendon inverse weight for diagonal approximation (length `ntendon`):
    /// `J·M⁻¹·Jᵀ` of the tendon's Jacobian at qpos0, made by
    /// [`Self::compute_invweight0`].
    pub tendon_invweight0: Vec<f64>,

    // Tendon wrapping path elements (indexed by wrap_id, grouped by tendon; total length = nwrap)
    /// Wrap object type (Site, Geom, Joint, Pulley).
    pub wrap_type: Vec<WrapType>,
    /// Object ID for the wrap point (site/geom/joint id), or `usize::MAX`
    /// for a pulley, which names none (MuJoCo 3.5.0's -1).
    pub wrap_objid: Vec<usize>,
    /// Wrap parameter (coefficient for Joint, divisor for Pulley, 0.0 for Site/Geom).
    pub wrap_prm: Vec<f64>,
    /// Sidesite ID for wrapping geom wrap objects. `usize::MAX` if no sidesite.
    /// Indexed in parallel with `wrap_type`/`wrap_objid`/`wrap_prm`.
    pub wrap_sidesite: Vec<usize>,

    // ==================== Equality Constraints (indexed by eq_id) ====================
    /// Number of equality constraints.
    pub neq: usize,
    /// Equality constraint type (Connect, Weld, Joint, Tendon, Distance, Flex).
    pub eq_type: Vec<EqualityType>,
    /// First object ID: a body for Connect/Weld, or a site under the site
    /// semantic ([`Self::eq_objtype`]); a joint for Joint, a tendon for
    /// Tendon, a geom for Distance, a flex for Flex.
    pub eq_obj1id: Vec<usize>,
    /// Second object ID, as the first's (the world body for a connect's or
    /// a weld's unwritten `body2`), or `usize::MAX` for none (a joint's or
    /// tendon's coupling to a constant, the world origin in Distance, every
    /// flex equality).
    pub eq_obj2id: Vec<usize>,
    /// The objects' type, MuJoCo's `eq_objtype`: a connect's or a weld's
    /// `Body` or `Site`, the two ids then naming sites, whose positions are
    /// the points and whose bodies carry the rows ([`Model::eq_bodies`]);
    /// `None` on every other kind, as MuJoCo leaves it unknown there.
    pub eq_objtype: Vec<MjObjectType>,
    /// Constraint parameters (meaning depends on type).
    /// - Connect: a point in body1's frame in `[0..3]`, one in body2's in
    ///   `[3..6]`; under the site semantic 0, unused (the points are the
    ///   sites')
    /// - Weld: the anchor in body2's frame in `[0..3]`, in body1's in `[3..6]`,
    ///   the relative orientation `[qw, qx, qy, qz]` in `[6..10]`, and the
    ///   torque scale in `[10]` (MuJoCo's `torquescale`, which scales the
    ///   rotational error and rows; 1 where none is written, MuJoCo's
    ///   default); under the site semantic `[10]` alone is read
    /// - Joint: polycoef[0..11] for polynomial coupling (degree ≤ 10; trailing zeros
    ///   give a lower degree, e.g. a quartic uses [0..5])
    /// - Tendon: polycoef[0..5] for polynomial coupling
    /// - Distance: target distance in `[0]`; `[1..10]` unused
    pub eq_data: Vec<[f64; 11]>,
    /// Whether this equality constraint is active.
    pub eq_active: Vec<bool>,
    /// Solver impedance parameters for this constraint.
    pub eq_solimp: Vec<[f64; 5]>,
    /// Solver reference parameters for this constraint.
    pub eq_solref: Vec<[f64; 2]>,
    /// Optional equality constraint names.
    pub eq_name: Vec<Option<String>>,

    // ==================== Options ====================
    /// Simulation timestep in seconds.
    pub timestep: f64,
    /// Gravity vector in world frame.
    pub gravity: Vector3<f64>,
    /// Default/reference joint positions.
    pub qpos0: DVector<f64>,
    /// Spring reference position in generalized coordinates (size nq).
    /// For hinge/slide: scalar springref value.
    /// For ball: quaternion \[w,x,y,z\] copied from qpos0.
    /// For free: 7D \[pos_x,y,z, quat_w,x,y,z\] copied from qpos0.
    /// MuJoCo ref: `m->qpos_spring` in mjModel (`engine_passive.c`: `mj_springdamper`).
    pub qpos_spring: Vec<f64>,
    /// Named state snapshots for quick reset.
    pub keyframes: Vec<Keyframe>,
    /// Wind velocity in world frame (for aerodynamic forces).
    pub wind: Vector3<f64>,
    /// Magnetic field in world frame (for magnetic actuators).
    pub magnetic: Vector3<f64>,
    /// Medium density (for fluid drag, kg/m³).
    pub density: f64,
    /// Medium viscosity (for fluid drag, Pa·s).
    pub viscosity: f64,

    // Solver options
    /// Maximum constraint solver iterations.
    pub solver_iterations: usize,
    /// Early termination tolerance for solver.
    pub solver_tolerance: f64,
    /// Constraint impedance ratio (for soft constraints).
    pub impratio: f64,
    /// Base regularization (softness) for PGS constraint matrix diagonal (default: 1e-6).
    /// CFM scales as `regularization + (1 - impedance) * regularization * 100`.
    pub regularization: f64,
    /// DEPRECATED: Friction smoothing factor — previously used for tanh transition.
    /// Friction loss is now handled by solver constraint rows (§29).
    /// Kept for serialization compatibility; not used in simulation.
    pub friction_smoothing: f64,
    /// Friction cone type: 0=pyramidal, 1=elliptic.
    pub cone: u8,
    /// The constraint Jacobian's layout (`<option jacobian>`); see
    /// [`Self::is_sparse`].
    pub jacobian: JacobianType,

    // Newton solver parameters (§15)
    /// Mean inertia: trace(M) / nv at qpos0. Scales the statistics of a solve
    /// over every row (`1/(meaninertia·nv)`): the primal solver's (Newton, CG),
    /// PGS's and noslip's.
    /// Computed at model build time by running CRBA at qpos0.
    pub stat_meaninertia: f64,
    /// Maximum line search iterations for Newton solver (default 50).
    pub ls_iterations: usize,
    /// Line search gradient tolerance for Newton solver (default 0.01).
    pub ls_tolerance: f64,
    /// Noslip solver iterations, after the main solver (MuJoCo's `mj_solNoSlip`; default 0).
    pub noslip_iterations: usize,
    /// Noslip solver tolerance (default 1e-6).
    pub noslip_tolerance: f64,
    /// Use body-weight diagonal approximation instead of exact M⁻¹ solve (DT-39).
    ///
    /// When `true`, `efc_diagApprox` is computed as an O(1) lookup from
    /// precomputed `body_invweight0` / `dof_invweight0` / `tendon_invweight0`
    /// instead of solving `M · w = J^T` per row (O(nv)).
    /// Default: `false` (exact diagonal, matching pre-DT-39 behavior).
    pub diagapprox_bodyweight: bool,

    /// Disable flags (bitmask for disabling default behaviors).
    pub disableflags: u32,
    /// Enable flags (bitmask for enabling optional behaviors).
    pub enableflags: u32,
    /// Per-group actuator disable bitmask. Bit `i` set = group `i` disabled.
    /// Parsed from `<option actuatorgroupdisable="2 5"/>` (space-separated
    /// list of group IDs, each 0–30) or set at runtime.
    pub disableactuator: u32,
    /// Group assignment per actuator (0–30). Default 0.
    /// Parsed from `<actuator><general group="..."/>`.
    pub actuator_group: Vec<i32>,

    // ==================== Contact Override (§41 S10) ====================
    /// Global contact margin override. Used when `ENABLE_OVERRIDE` is set.
    /// Default: 0.0. Parsed from `<option o_margin="..."/>`.
    pub o_margin: f64,
    /// Global contact solver reference override `[timeconst, dampratio]`.
    /// Default: `[0.02, 1.0]`. Parsed from `<option o_solref="..."/>`.
    pub o_solref: [f64; 2],
    /// Global contact solver impedance override `[dmin, dmax, width, midpoint, power]`.
    /// Default: `[0.9, 0.95, 0.001, 0.5, 2.0]`. Parsed from `<option o_solimp="..."/>`.
    pub o_solimp: [f64; 5],
    /// Global contact friction override `[tan1, tan2, torsional, rolling1, rolling2]`.
    /// Default: `[1.0, 1.0, 0.005, 0.0001, 0.0001]`. Parsed from `<option o_friction="..."/>`.
    pub o_friction: [f64; 5],

    /// Maximum iterations for GJK/EPA convex collision solver (default: 35).
    /// MuJoCo ref: `mjOption.ccd_iterations` in `mjmodel.h`.
    pub ccd_iterations: usize,
    /// Convergence tolerance for GJK/EPA convex collision solver (default: 1e-6).
    /// MuJoCo ref: `mjOption.ccd_tolerance` in `mjmodel.h`.
    pub ccd_tolerance: f64,

    /// Maximum Newton iterations for SDF closest-surface-point refinement (default: 10).
    /// MuJoCo ref: `mjOption.sdf_iterations` in `mjmodel.h`.
    pub sdf_iterations: usize,
    /// Number of initial sample points for SDF collision search (default: 40).
    /// MuJoCo ref: `mjOption.sdf_initpoints` in `mjmodel.h`.
    pub sdf_initpoints: usize,
    /// Maximum contacts per SDF-SDF pair (default: 50), of those already
    /// found: the octree tier keeps at most that many spread over its leaves,
    /// the grid tier at most that many by depth and spacing
    /// (`collision/sdf_collide.rs`). So it bounds the constraint solve, not
    /// detection, whose cost the SDF grids set: the octree's leaf cell is no
    /// larger than twice the finer of the two shapes' grid cells. An SDF
    /// against a plane keeps at most 8, whatever this is.
    pub sdf_maxcontact: usize,

    /// Integration method.
    pub integrator: Integrator,
    /// Contact constraint solver algorithm (PGS or CG).
    pub solver_type: SolverType,

    // ==================== Cached Implicit Integration Parameters ====================
    // These are pre-computed from joint properties for implicit spring-damper integration.
    // Avoids O(nv) allocation per step by caching model-invariant diagonal matrices.
    /// Diagonal stiffness matrix K for implicit integration (length nv).
    /// `K\[i\]` = jnt_stiffness for Hinge/Slide DOFs, 0 for Ball/Free DOFs.
    pub implicit_stiffness: DVector<f64>,
    /// Diagonal damping matrix D for implicit integration (length nv).
    /// `D\[i\]` = jnt_damping for Hinge/Slide, dof_damping for Ball/Free DOFs.
    pub implicit_damping: DVector<f64>,
    /// Spring equilibrium positions for implicit integration (length nv).
    /// `q_eq\[i\]` = jnt_springref for Hinge/Slide, 0 for Ball/Free DOFs.
    pub implicit_springref: DVector<f64>,

    // ==================== Pre-computed Kinematic Data ====================
    // These are computed once at model construction to avoid O(n) lookups
    // in the inner loops of CRBA and RNE, achieving O(n) vs O(n³) complexity.
    /// For each body: the root of its WELD GROUP, mirroring `MuJoCo`'s
    /// `body_weldid`.
    ///
    /// Bodies joined by zero-dof (fixed) joints are one rigid body and share a
    /// weld id — the nearest ancestor that contributes degrees of freedom, or
    /// the world. A body with no joint is welded to its parent, so a jointless
    /// body hanging off the world joins **weld group 0** along with the ground.
    ///
    /// ⛔ This is what the collision filter must compare, not `body_parent`.
    /// Two SIBLINGS can belong to one weld group's interior — a welded plate
    /// and a hinged arm both hanging off the same chassis — and a parent-child
    /// test cannot see that they may not collide.
    ///
    /// ⚠ Computed by [`compute_ancestors`](Self::compute_ancestors), not at
    /// push time, because it needs the whole tree.
    pub body_weldid: Vec<usize>,

    /// For each body: list of ancestor joint indices (from body to root).
    /// `body_ancestor_joints[i]` contains all joints in the kinematic chain
    /// from body `i` to the world. Empty for body 0 (world).
    pub body_ancestor_joints: Vec<Vec<usize>>,

    /// For each body: set of ancestor joint indices for O(1) membership testing.
    /// Multi-word bitmask: `body_ancestor_mask[body_id][word]` where word = jnt_id / 64.
    /// Bit (jnt_id % 64) is set if joint jnt_id is an ancestor of this body.
    /// Supports unlimited joints with O(1) lookup per word.
    pub body_ancestor_mask: Vec<Vec<u64>>,

    // ==================== Name↔Index Lookup (§59) ====================
    /// Body name → index. Populated from `body_name` entries.
    pub body_name_to_id: HashMap<String, usize>,
    /// Joint name → index. Populated from `jnt_name` entries.
    pub jnt_name_to_id: HashMap<String, usize>,
    /// Geom name → index. Populated from `geom_name` entries.
    pub geom_name_to_id: HashMap<String, usize>,
    /// Site name → index. Populated from `site_name` entries.
    pub site_name_to_id: HashMap<String, usize>,
    /// Tendon name → index. Populated from `tendon_name` entries.
    pub tendon_name_to_id: HashMap<String, usize>,
    /// Actuator name → index. Populated from `actuator_name` entries.
    pub actuator_name_to_id: HashMap<String, usize>,
    /// Sensor name → index. Populated from `sensor_name` entries.
    pub sensor_name_to_id: HashMap<String, usize>,
    /// Mesh name → index. Populated from `mesh_name` entries.
    pub mesh_name_to_id: HashMap<String, usize>,
    /// Height field name → index. Populated from `hfield_name` entries.
    pub hfield_name_to_id: HashMap<String, usize>,
    /// Equality constraint name → index. Populated from `eq_name` entries.
    pub eq_name_to_id: HashMap<String, usize>,
    /// Keyframe name → index. Populated from `keyframes[i].name`.
    pub keyframe_name_to_id: HashMap<String, usize>,

    // ==================== Explicit Contact Pairs/Excludes ====================
    /// Explicit contact pairs from `<contact><pair>`.
    /// Processed in mechanism 2 (bypass kinematic and bitmask filters).
    pub contact_pairs: Vec<ContactPair>,
    /// Explicit pair geom-pair set for O(1) lookup during automatic pipeline.
    /// Canonical key: `(min(geom1, geom2), max(geom1, geom2))`.
    /// Used to suppress automatic-pipeline contacts for pairs that have explicit overrides.
    pub contact_pair_set: HashSet<(usize, usize)>,
    /// The excluded body pairs, MuJoCo's `exclude_signature`: each
    /// `<contact><exclude>`'s bodies as `(lower, higher)`, the list in
    /// ascending order with a repeated exclude kept, as MuJoCo's compiler
    /// sorts it (`user_model.cc:4969-4973`). Collision finds a pair by binary
    /// search, so the order is required: [`Self::check_excludes`] checks it,
    /// called by [`Self::try_make_data`]; a list changed after that is not
    /// checked again.
    pub contact_excludes: Vec<(usize, usize)>,

    // ==================== User Callbacks (DT-79) ====================
    /// Passive force callback; when it runs: [`CbPassive`](super::callbacks::CbPassive).
    pub cb_passive: Option<super::callbacks::CbPassive>,
    /// Control callback; when it runs: [`CbControl`](super::callbacks::CbControl).
    pub cb_control: Option<super::callbacks::CbControl>,
    /// Contact filter callback; when it runs, in place of the geoms' bitmask:
    /// [`CbContactFilter`](super::callbacks::CbContactFilter).
    pub cb_contactfilter: Option<super::callbacks::CbContactFilter>,
    /// User sensor callback: called for `MjSensorType::User` sensors.
    pub cb_sensor: Option<super::callbacks::CbSensor>,
    /// User actuator dynamics callback: called for `ActuatorDynamics::User`
    /// and for a plugin's actuator with no dynamics and an activation (see
    /// [`CbActDyn`](super::callbacks::CbActDyn)).
    pub cb_act_dyn: Option<super::callbacks::CbActDyn>,
    /// User actuator gain callback: called for `GainType::User`.
    pub cb_act_gain: Option<super::callbacks::CbActGain>,
    /// User actuator bias callback: called for `BiasType::User`.
    pub cb_act_bias: Option<super::callbacks::CbActBias>,

    // ==================== Per-element User Data (§55) ====================
    /// Per-body user data. Each inner vec has length nuser_body.
    pub body_user: Vec<Vec<f64>>,
    /// Per-joint user data. Each inner vec has length nuser_jnt.
    pub jnt_user: Vec<Vec<f64>>,
    /// Per-geom user data. Each inner vec has length nuser_geom.
    pub geom_user: Vec<Vec<f64>>,
    /// Per-site user data. Each inner vec has length nuser_site.
    pub site_user: Vec<Vec<f64>>,
    /// Per-tendon user data. Each inner vec has length nuser_tendon.
    pub tendon_user: Vec<Vec<f64>>,
    /// Per-actuator user data. Each inner vec has length nuser_actuator.
    pub actuator_user: Vec<Vec<f64>>,
    /// Per-sensor user data. Each inner vec has length nuser_sensor.
    pub sensor_user: Vec<Vec<f64>>,
    /// Number of user data values per body (resolved, >= 0 after build).
    pub nuser_body: i32,
    /// Number of user data values per joint.
    pub nuser_jnt: i32,
    /// Number of user data values per geom.
    pub nuser_geom: i32,
    /// Number of user data values per site.
    pub nuser_site: i32,
    /// Number of user data values per tendon.
    pub nuser_tendon: i32,
    /// Number of user data values per actuator.
    pub nuser_actuator: i32,
    /// Number of user data values per sensor.
    pub nuser_sensor: i32,

    // ==================== Plugin Instances (§66) ====================
    /// Number of plugin instances.
    pub nplugin: usize,
    /// Total plugin state values across all instances.
    pub npluginstate: usize,

    /// Per-body plugin instance ID; `None` = no plugin. Length: `nbody`.
    pub body_plugin: Vec<Option<usize>>,
    /// Per-geom plugin instance ID; `None` = no plugin. Length: `ngeom`.
    pub geom_plugin: Vec<Option<usize>>,
    /// Per-actuator plugin instance ID; `None` = not a plugin actuator. Length: `nu`.
    pub actuator_plugin: Vec<Option<usize>>,
    /// Per-sensor plugin instance ID; `None` = not a plugin sensor. Length: `nsensor`.
    pub sensor_plugin: Vec<Option<usize>>,

    /// Plugin trait objects for runtime dispatch. Length: `nplugin`.
    pub plugin_objects: Vec<Arc<dyn Plugin>>,
    /// Plugin `need_stage` per instance (for sensor dispatch). Length: `nplugin`.
    pub plugin_needstage: Vec<PluginStage>,
    /// Plugin capabilities per instance (cached). Length: `nplugin`.
    pub plugin_capabilities: Vec<PluginCapabilities>,

    /// Address in `Data::plugin_state` for each instance. Length: `nplugin`.
    pub plugin_stateadr: Vec<usize>,
    /// Number of state values per instance. Length: `nplugin`.
    pub plugin_statenum: Vec<usize>,

    /// Flattened plugin config attributes (concatenated key=value strings).
    pub plugin_attr: Vec<String>,
    /// Address into `plugin_attr` per instance. Length: `nplugin`.
    pub plugin_attradr: Vec<usize>,
    /// Number of attributes per instance. Length: `nplugin`.
    pub plugin_attrnum: Vec<usize>,

    /// Plugin instance names (for MJCF `instance` attribute lookup). Length: `nplugin`.
    pub plugin_name: Vec<Option<String>>,
}

impl Model {
    /// Whether a dual solver runs, PGS or noslip, which read
    /// `Data::efc_AR`: MuJoCo's `mj_isDual` (`engine_core_constraint.c:88-94`).
    #[must_use]
    pub fn is_dual(&self) -> bool {
        self.solver_type == SolverType::PGS || self.noslip_iterations > 0
    }

    /// Whether the constraint pipeline takes its sparse path, MuJoCo's
    /// `mj_isSparse` (`engine_core_util.c:32-39`): a sparse Jacobian, or the
    /// automatic one from 60 dofs.
    #[must_use]
    pub fn is_sparse(&self) -> bool {
        match self.jacobian {
            JacobianType::Dense => false,
            JacobianType::Sparse => true,
            JacobianType::Auto => self.nv >= 60,
        }
    }

    /// The bounds the forward pass clamps actuator `i`'s control to, unless
    /// `DISABLE_CLAMPCTRL` is set: its `actuator_ctrlrange` where
    /// `actuator_ctrllimited`, else none, `(-inf, inf)`, as MuJoCo's
    /// `clampVec` reads the two (`engine_forward.c:307-309`).
    ///
    /// # Panics
    /// Panics if `i` is not an actuator of the model's flags and ranges.
    #[must_use]
    pub fn actuator_ctrl_bounds(&self, i: usize) -> (f64, f64) {
        if self.actuator_ctrllimited[i] {
            self.actuator_ctrlrange[i]
        } else {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// The bounds the forward pass clamps actuator `i`'s force to: its
    /// `actuator_forcerange` where `actuator_forcelimited`, else none,
    /// `(-inf, inf)` (`engine_forward.c:540-541`).
    ///
    /// # Panics
    /// Panics if `i` is not an actuator of the model's flags and ranges.
    #[must_use]
    pub fn actuator_force_bounds(&self, i: usize) -> (f64, f64) {
        if self.actuator_forcelimited[i] {
            self.actuator_forcerange[i]
        } else {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// The two bodies connect or weld `eq` acts on, as MuJoCo 3.5.0 reads
    /// them: its objects, or under the site semantic (`eq_objtype` `Site`)
    /// their sites' bodies (`site_bodyid`, `engine_core_constraint.c:438-443`,
    /// `:1113-1117`).
    #[must_use]
    pub fn eq_bodies(&self, eq: usize) -> (usize, usize) {
        let (obj1, obj2) = (self.eq_obj1id[eq], self.eq_obj2id[eq]);
        if self.eq_objtype[eq] == MjObjectType::Site {
            (self.site_body[obj1], self.site_body[obj2])
        } else {
            (obj1, obj2)
        }
    }

    /// Get reference position for specified joint (from qpos0).
    ///
    /// Returns `None` if `jnt_id` is out of bounds.
    #[must_use]
    pub fn joint_qpos0(&self, jnt_id: usize) -> Option<&[f64]> {
        if jnt_id >= self.njnt {
            return None;
        }
        let start = self.jnt_qpos_adr[jnt_id];
        let len = self.jnt_type[jnt_id].nq();
        Some(&self.qpos0.as_slice()[start..start + len])
    }

    /// Look up element index by name (O(1) via HashMap).
    ///
    /// Returns `None` if the name does not exist for the given element type.
    ///
    /// # Example
    ///
    /// ```ignore
    /// use sim_core::ElementType;
    /// let joint_id = model.name2id(ElementType::Joint, "shoulder").unwrap();
    /// ```
    #[must_use]
    pub fn name2id(&self, element: super::enums::ElementType, name: &str) -> Option<usize> {
        use super::enums::ElementType;
        match element {
            ElementType::Body => self.body_name_to_id.get(name).copied(),
            ElementType::Joint => self.jnt_name_to_id.get(name).copied(),
            ElementType::Geom => self.geom_name_to_id.get(name).copied(),
            ElementType::Site => self.site_name_to_id.get(name).copied(),
            ElementType::Tendon => self.tendon_name_to_id.get(name).copied(),
            ElementType::Actuator => self.actuator_name_to_id.get(name).copied(),
            ElementType::Sensor => self.sensor_name_to_id.get(name).copied(),
            ElementType::Mesh => self.mesh_name_to_id.get(name).copied(),
            ElementType::Hfield => self.hfield_name_to_id.get(name).copied(),
            ElementType::Equality => self.eq_name_to_id.get(name).copied(),
            ElementType::Keyframe => self.keyframe_name_to_id.get(name).copied(),
        }
    }

    /// Look up element name by index (O(1) via Vec indexing).
    ///
    /// Returns `None` if the index is out of bounds or the element has no name.
    #[must_use]
    pub fn id2name(&self, element: super::enums::ElementType, id: usize) -> Option<&str> {
        use super::enums::ElementType;
        match element {
            ElementType::Body => self.body_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Joint => self.jnt_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Geom => self.geom_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Site => self.site_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Tendon => self.tendon_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Actuator => self.actuator_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Sensor => self.sensor_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Mesh => self.mesh_name.get(id).map(String::as_str),
            ElementType::Hfield => self.hfield_name.get(id).map(String::as_str),
            ElementType::Equality => self.eq_name.get(id).and_then(|n| n.as_deref()),
            ElementType::Keyframe => self
                .keyframes
                .get(id)
                .map(|k| k.name.as_str())
                .filter(|n| !n.is_empty()),
        }
    }

    // ==================== Callback Setters (DT-79) ====================

    /// Set the passive force callback, replacing any callback already set.
    ///
    /// There is one slot. To run two callbacks, clone the current one out of
    /// [`Model::cb_passive`] and call it from the new closure (a clone shares
    /// the closure and its state):
    ///
    /// ```
    /// # use sim_core::Model;
    /// # fn main() -> Result<(), sim_core::StepError> {
    /// let mut model = Model::n_link_pendulum(1, 1.0, 0.1);
    /// model.set_passive_callback(|_, data| data.qfrc_passive[0] += 1.0);
    /// let first = model.cb_passive.clone();
    /// model.set_passive_callback(move |m, data| {
    ///     if let Some(cb) = &first {
    ///         (cb.0)(m, data);
    ///     }
    ///     data.qfrc_passive[0] += 2.0;
    /// });
    /// let mut data = model.make_data();
    /// data.forward(&model)?;
    /// assert!((data.qfrc_passive[0] - 3.0).abs() < 1e-12);
    /// # Ok(())
    /// # }
    /// ```
    pub fn set_passive_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &mut super::data::Data) + Send + Sync + 'static,
    {
        self.cb_passive = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the passive force callback.
    pub fn clear_passive_callback(&mut self) {
        self.cb_passive = None;
    }

    /// Set the control callback, replacing any callback already set; to run
    /// two, chain them as [`Self::set_passive_callback`]'s example does.
    pub fn set_control_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &mut super::data::Data) + Send + Sync + 'static,
    {
        self.cb_control = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the control callback.
    pub fn clear_control_callback(&mut self) {
        self.cb_control = None;
    }

    /// Set the contact filter callback, which replaces the geoms'
    /// contype/conaffinity test (see
    /// [`CbContactFilter`](super::callbacks::CbContactFilter)), replacing any
    /// callback already set; to run two, chain them as
    /// [`Self::set_passive_callback`]'s example does, deciding how to combine
    /// their results.
    ///
    /// The callback receives `(model, data, geom1_id, geom2_id)`, the geoms
    /// in MuJoCo's type order, and should return `true` to KEEP the contact,
    /// `false` to REJECT it.
    pub fn set_contactfilter_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &super::data::Data, usize, usize) -> bool + Send + Sync + 'static,
    {
        self.cb_contactfilter = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the contact filter callback.
    pub fn clear_contactfilter_callback(&mut self) {
        self.cb_contactfilter = None;
    }

    /// Set the user sensor callback, replacing any callback already set; to
    /// run two, chain them as [`Self::set_passive_callback`]'s example does.
    ///
    /// Called for each `MjSensorType::User` sensor at the appropriate stage.
    pub fn set_sensor_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &mut super::data::Data, usize, super::enums::SensorStage)
            + Send
            + Sync
            + 'static,
    {
        self.cb_sensor = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the sensor callback.
    pub fn clear_sensor_callback(&mut self) {
        self.cb_sensor = None;
    }

    /// Set the user actuator dynamics callback, replacing any callback already
    /// set; to run two, chain them as [`Self::set_passive_callback`]'s example
    /// does, deciding how to combine their results.
    ///
    /// Called for each actuator with `ActuatorDynamics::User`, and for a
    /// plugin's actuator with no dynamics and an activation. With one
    /// activation it returns that activation's `act_dot`; with more it writes
    /// their `act_dot` (see [`super::callbacks::CbActDyn`]).
    pub fn set_act_dyn_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &mut super::data::Data, usize) -> f64 + Send + Sync + 'static,
    {
        self.cb_act_dyn = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the actuator dynamics callback.
    pub fn clear_act_dyn_callback(&mut self) {
        self.cb_act_dyn = None;
    }

    /// Set the user actuator gain callback, replacing any callback already
    /// set; to run two, chain them as [`Self::set_passive_callback`]'s example
    /// does, deciding how to combine their results.
    ///
    /// Called for each actuator with `GainType::User`.
    /// Should return the gain value. Without a callback the gain is 1, as
    /// MuJoCo's.
    pub fn set_act_gain_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &super::data::Data, usize) -> f64 + Send + Sync + 'static,
    {
        self.cb_act_gain = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the actuator gain callback.
    pub fn clear_act_gain_callback(&mut self) {
        self.cb_act_gain = None;
    }

    /// Set the user actuator bias callback, replacing any callback already
    /// set; to run two, chain them as [`Self::set_passive_callback`]'s example
    /// does, deciding how to combine their results.
    ///
    /// Called for each actuator with `BiasType::User`.
    /// Should return the bias value.
    pub fn set_act_bias_callback<F>(&mut self, f: F)
    where
        F: Fn(&Self, &super::data::Data, usize) -> f64 + Send + Sync + 'static,
    {
        self.cb_act_bias = Some(super::callbacks::Callback(std::sync::Arc::new(f)));
    }

    /// Clear the actuator bias callback.
    pub fn clear_act_bias_callback(&mut self) {
        self.cb_act_bias = None;
    }

    /// Check if joint is an ancestor of body using pre-computed data.
    ///
    /// Uses O(1) multi-word bitmask lookup for all model sizes.
    /// Returns `false` for invalid body_id or jnt_id (no panic).
    #[inline]
    #[must_use]
    pub fn is_ancestor(&self, body_id: usize, jnt_id: usize) -> bool {
        // Bounds check for body_id
        if body_id >= self.body_ancestor_mask.len() {
            return false;
        }
        let word = jnt_id / 64;
        let bit = jnt_id % 64;
        if word < self.body_ancestor_mask[body_id].len() {
            (self.body_ancestor_mask[body_id][word] & (1u64 << bit)) != 0
        } else {
            false // Joint ID out of range
        }
    }

    // ==================== Address Ranges ====================

    /// Body `body`'s joints: `body_jnt_adr[body]` up to that plus
    /// `body_jnt_num[body]`, empty for a body with none, whose address is `None`.
    #[inline]
    #[must_use]
    pub fn body_jnt_range(&self, body: usize) -> std::ops::Range<usize> {
        self.body_jnt_adr[body].map_or(0..0, |adr| adr..adr + self.body_jnt_num[body])
    }

    /// Body `body`'s dofs: `body_dof_adr[body]` up to that plus
    /// `body_dof_num[body]`, empty for a body with none, whose address is `None`.
    #[inline]
    #[must_use]
    pub fn body_dof_range(&self, body: usize) -> std::ops::Range<usize> {
        self.body_dof_adr[body].map_or(0..0, |adr| adr..adr + self.body_dof_num[body])
    }

    /// Body `body`'s geoms: `body_geom_adr[body]` up to that plus
    /// `body_geom_num[body]`, empty for a body with none, whose address is `None`.
    #[inline]
    #[must_use]
    pub fn body_geom_range(&self, body: usize) -> std::ops::Range<usize> {
        self.body_geom_adr[body].map_or(0..0, |adr| adr..adr + self.body_geom_num[body])
    }

    /// Actuator `actuator`'s activations: `actuator_act_adr[actuator]` up to
    /// that plus `actuator_act_num[actuator]`, empty for an actuator with
    /// none, whose address is `None`.
    #[inline]
    #[must_use]
    pub fn actuator_act_range(&self, actuator: usize) -> std::ops::Range<usize> {
        self.actuator_act_adr[actuator]
            .map_or(0..0, |adr| adr..adr + self.actuator_act_num[actuator])
    }

    // ==================== Convenience Name Lookups ====================

    /// Look up joint ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn joint_id(&self, name: &str) -> Option<usize> {
        self.jnt_name_to_id.get(name).copied()
    }

    /// Look up sensor ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn sensor_id(&self, name: &str) -> Option<usize> {
        self.sensor_name_to_id.get(name).copied()
    }

    /// Look up actuator ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn actuator_id(&self, name: &str) -> Option<usize> {
        self.actuator_name_to_id.get(name).copied()
    }

    /// Look up body ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn body_id(&self, name: &str) -> Option<usize> {
        self.body_name_to_id.get(name).copied()
    }

    /// Look up geom ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn geom_id(&self, name: &str) -> Option<usize> {
        self.geom_name_to_id.get(name).copied()
    }

    /// Look up site ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn site_id(&self, name: &str) -> Option<usize> {
        self.site_name_to_id.get(name).copied()
    }

    /// Look up tendon ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn tendon_id(&self, name: &str) -> Option<usize> {
        self.tendon_name_to_id.get(name).copied()
    }

    /// Look up keyframe ID by name. Returns `None` if not found.
    #[inline]
    #[must_use]
    pub fn keyframe_id(&self, name: &str) -> Option<usize> {
        self.keyframe_name_to_id.get(name).copied()
    }
}
