//! Data struct definition, Clone impl, and core accessor methods.
//!
//! [`Data`] is the dynamic simulation state: generalized coordinates (qpos, qvel),
//! computed quantities (body poses, forces, contacts), and solver state.
//! It is the mutable counterpart to [`Model`] — one `Data` is created per
//! simulation environment via `model.make_data()`.

use nalgebra::{DMatrix, DVector, Matrix3, UnitQuaternion, Vector3};

// Imports from sibling modules
use super::body_wrench::BodyWrench;
use super::enums::{ConstraintState, ConstraintType, ResetError, SleepState};
use super::model::Model;
use super::model_init::InitSleepRefusal;

use super::contact_types::Contact;
use super::enums::SolverStat;

// Spatial algebra (extracted in Phase 2)
use crate::dynamics::SpatialVector;

/// Dynamic simulation state (like mjData).
///
/// This contains the current state and computed quantities (body poses,
/// forces, contacts). Its arrays sized by the model are allocated by
/// [`Model::make_data`](crate::Model::make_data); a step still allocates.
///
/// # State
///
/// As MuJoCo splits it (`mjtState`, `mjdata.h:27-52`): the full physics state
/// (`mjSTATE_FULLPHYSICS`: `time`, `qpos`, `qvel`, `act`, `history`,
/// `plugin_state`), the inputs (`ctrl`, `qfrc_applied`, `xfrc_applied`,
/// `mocap_pos`, `mocap_quat`; MuJoCo's `eq_active` is the model's here, and
/// there is no `userdata`) and the warm start (`qacc_warmstart`). Outside that
/// split, the sleep state (`tree_asleep`, which the other sleep arrays follow)
/// is state too: a `Data` given only the fields above wakes the sleeping
/// trees. The rest (xpos, xquat, qfrc_*, etc.) is computed by the forward
/// pass.
#[derive(Debug)]
#[allow(non_snake_case)] // qM matches MuJoCo naming convention
#[allow(clippy::struct_excessive_bools)] // MuJoCo lazy evaluation flags (flg_rnepost, flg_subtreevel, etc.)
pub struct Data {
    // ==================== Generalized Coordinates ====================
    /// Joint positions (length `nq`) - includes quaternion components for ball/free joints.
    pub qpos: DVector<f64>,
    /// Joint velocities (length `nv`).
    pub qvel: DVector<f64>,
    /// Joint accelerations (length `nv`) - computed by forward dynamics: the
    /// constraint solver's result, else `M⁻¹ (qfrc_smooth + qfrc_constraint)`,
    /// as MuJoCo's `mj_fwdConstraint` leaves it. Under Implicit and ImplicitFast
    /// this is still the explicit acceleration, while the step advances `qvel`
    /// with the implicit one, `(M − h·∂f/∂v)⁻¹ (qfrc_smooth + qfrc_constraint)`,
    /// as in MuJoCo. Under ImplicitSpringDamper (not a MuJoCo integrator) it is
    /// the implicit acceleration `(v_new - qvel) / h`.
    pub qacc: DVector<f64>,
    /// Warm-start for constraint solver (length `nv`).
    pub qacc_warmstart: DVector<f64>,

    // ==================== Control / Actuation ====================
    /// Actuator control inputs (length `nu`).
    pub ctrl: DVector<f64>,
    /// Actuator activation states (length `na`) (for muscles/filters).
    pub act: DVector<f64>,
    /// Actuator forces in joint space (length `nv`).
    pub qfrc_actuator: DVector<f64>,

    /// Actuator length (gear * transmission_length, length `nu`).
    /// For Joint transmission on a hinge or slide: `gear * qpos[qpos_adr]`; on a
    /// ball joint, the rotation's axis-angle vector along the moment; on a
    /// free joint, 0.
    /// For Tendon transmission: `gear * ten_length[tendon_id]`.
    /// A sleeping actuator's keeps its last value while some dof sleeps, as
    /// MuJoCo's `mj_transmission` skips it.
    pub actuator_length: Vec<f64>,

    /// Actuator velocity (length `nu`): the actuator's moment row times
    /// `qvel`, summed as MuJoCo sums it (`mj_actuator_velocity`); 0 when
    /// actuation is disabled.
    pub actuator_velocity: Vec<f64>,

    /// Actuator force output (length `nu`).
    /// The scalar force produced by each actuator after gain/bias/activation.
    pub actuator_force: Vec<f64>,

    /// Actuator moment vectors (length `nu`, each nv-dimensional).
    /// Populated for Site, Body and slider-crank transmissions and for Joint
    /// transmissions on a ball or free joint; zero for a Joint transmission
    /// on a hinge or slide and for a Tendon transmission, and for a sleeping
    /// actuator while some dof sleeps.
    /// Maps scalar actuator force to generalized forces: `qfrc += moment * force`.
    pub actuator_moment: Vec<DVector<f64>>,
    /// Whether actuator `i`'s moment is empty, as MuJoCo's moment row
    /// (`moment_rownnz` 0) is for an actuator its position stage skips as
    /// asleep: each position stage's transmission sets it, true where it skips
    /// the actuator as asleep while some dof sleeps; a reset makes every one
    /// true until a position stage runs. The actuation reads no velocity and
    /// maps no force through an empty one, in a pass that skips the position
    /// stage too.
    pub(crate) actuator_moment_empty: Vec<bool>,

    /// Activation time-derivative (length `na`).
    /// Computed by `mj_fwd_actuation()`, integrated by the integrator (Euler/RK4).
    /// Separating derivative from integration matches MuJoCo's `mjData.act_dot`
    /// and is required for correct RK4 integration of activation states.
    pub act_dot: DVector<f64>,

    /// History buffers (length `nhistory`): one per actuator or sensor with
    /// `nsample > 0`, at its `historyadr`, laid out `[user, cursor,
    /// times(n), values(n * dim)]`. `user` is a sensor's last compute tick in
    /// interval mode; `cursor` is the physical index of the newest sample.
    /// Made and reset with timestamps one timestep apart ending at
    /// `-timestep` (an interval sensor's one period apart, rounded up to a
    /// timestep) and values 0; a step inserts a sample of each buffered
    /// actuator's `ctrl` and each buffered sensor, an interval sensor's only
    /// on its tick. MuJoCo: `mjData.history`, part of its physics state.
    pub history: Vec<f64>,

    // ==================== Mocap Bodies ====================
    /// Mocap body positions in world frame (length nmocap).
    /// User-settable: modified between steps to drive mocap body poses.
    /// Initialized to the body_pos offset for each mocap body.
    pub mocap_pos: Vec<Vector3<f64>>,
    /// Mocap body orientations in world frame (length nmocap).
    /// User-settable: modified between steps to drive mocap body poses.
    /// Initialized to the body_quat offset for each mocap body.
    pub mocap_quat: Vec<UnitQuaternion<f64>>,

    // ==================== Computed Body States (from FK - outputs, not inputs) ====================
    /// Body positions in world frame (length `nbody`).
    pub xpos: Vec<Vector3<f64>>,
    /// Body orientations in world frame (length `nbody`).
    pub xquat: Vec<UnitQuaternion<f64>>,
    /// Body rotation matrices (cached) (length `nbody`).
    pub xmat: Vec<Matrix3<f64>>,
    /// Body inertial frame positions (length `nbody`).
    pub xipos: Vec<Vector3<f64>>,
    /// Body inertial frame rotations (length `nbody`).
    pub ximat: Vec<Matrix3<f64>>,
    /// Joint anchor positions in world frame (length `njnt`).
    ///
    /// Computed in the **partial frame** during forward kinematics: the world
    /// pose accumulated through this body's parent, body offset, and the joints
    /// that PRECEDE this one on the same body — but NOT this joint's own
    /// rotation or any later joint. For a single-joint body this equals the
    /// final-frame anchor; for a multi-joint body the later joints must not
    /// rotate an earlier joint's anchor (the `joint_motion_subspace` bug fix).
    pub xanchor: Vec<Vector3<f64>>,
    /// Joint axes in world frame (length `njnt`), in the same partial frame as
    /// [`Self::xanchor`]: each joint's `jnt_axis` turned into it, except a free
    /// joint's, which is its `jnt_axis` unturned (MuJoCo `mj_kinematics1`). A
    /// ball's and a free joint's motion subspace reads the body's rotation,
    /// [`Self::xmat`], not this.
    pub xaxis: Vec<Vector3<f64>>,

    // Geom poses (for collision detection)
    /// Geom positions in world frame (length `ngeom`).
    pub geom_xpos: Vec<Vector3<f64>>,
    /// Geom rotation matrices (length `ngeom`).
    pub geom_xmat: Vec<Matrix3<f64>>,

    // Site poses (for attachment points, sensors)
    /// Site positions in world frame (length `nsite`).
    pub site_xpos: Vec<Vector3<f64>>,
    /// Site rotation matrices (length `nsite`).
    pub site_xmat: Vec<Matrix3<f64>>,
    /// Site orientations in world frame (length `nsite`).
    pub site_xquat: Vec<UnitQuaternion<f64>>,

    // ==================== Flex Vertex Poses ====================
    /// World-frame flex vertex positions (copied from qpos each step).
    /// Length `nflexvert`. Updated by `mj_flex()`.
    pub flexvert_xpos: Vec<Vector3<f64>>,

    // ==================== Flex Edge Pre-computed Fields ====================
    /// Pre-computed edge lengths (Euclidean distance between endpoints).
    /// Length `nflexedge`. Computed after `mj_flex()` syncs `flexvert_xpos`;
    /// a rigid flex's are not (0 from the reset), as MuJoCo's `mj_flex`.
    pub flexedge_length: Vec<f64>,
    /// Edge elongation velocities, `flexedge_J · qvel`, by the velocity
    /// stage (MuJoCo's `mj_fwdVelocity`): 0 for an edge whose Jacobian is not
    /// made, a rigid flex's included. Length `nflexedge`.
    pub flexedge_velocity: Vec<f64>,
    /// Sparse edge Jacobian values (CSR data array).
    /// Length `total_nnz` (sum of `model.flexedge_J_rownnz`).
    /// `flexedge_J[rowadr[e] + j]` is the Jacobian value for edge `e`,
    /// column `colind[rowadr[e] + j]`.
    #[allow(non_snake_case)]
    pub flexedge_J: Vec<f64>,
    /// Each flex element's box, `[cx, cy, cz, hx, hy, hz]`, over its
    /// vertices' positions, its half-sizes grown by its flex's radius
    /// (MuJoCo's `mjData.flexelem_aabb`), by `mj_flex`. Length `nflexelem`.
    pub flexelem_aabb: Vec<[f64; 6]>,
    /// Each flex hierarchy node's box in the world's axes (MuJoCo's
    /// `mjData.bvh_aabb_dyn`): a leaf its element's, an inner node its
    /// children's together, by `mj_flex`; left as they were while the
    /// midphase is disabled. Length `nbvhdynamic`.
    pub bvh_aabb_dyn: Vec<[f64; 6]>,

    // ==================== Velocities (computed from qvel) ====================
    /// Each body's spatial velocity `[angular; linear]` in the world's
    /// orientation about its tree's subtree centre of mass (length `nbody`),
    /// MuJoCo's `cvel`, made by the velocity stage (`mj_comVel`): its
    /// parent's plus `cdof · qvel` over its dofs.
    pub cvel: Vec<SpatialVector>,
    /// Each dof's motion axis `[angular; linear]` in the world's orientation
    /// about its tree's subtree centre of mass (length `nv`), MuJoCo's
    /// `cdof`, made by the position stage (`mj_comPos`).
    pub cdof: Vec<SpatialVector>,
    /// Each dof's motion axis's rate (length `nv`), MuJoCo's `cdof_dot`, made
    /// by the velocity stage (`mj_comVel`): the axis crossed by the body's
    /// velocity before its joint moves it (a free joint's rotation: after
    /// the joint's translation), as motion vectors; 0 for a free joint's
    /// translation.
    pub cdof_dot: Vec<SpatialVector>,

    // ==================== RNE Intermediate Quantities ====================
    /// `mj_rne`'s body accelerations (length `nbody`), in `cvel`'s frame: the
    /// world's `[0; −gravity]` (0 with gravity disabled), each body's its
    /// parent's plus `cdof_dot · qvel`.
    pub cacc_bias: Vec<SpatialVector>,
    /// `mj_rne`'s body forces (length `nbody`), in `cvel`'s frame: each
    /// body's `cinert · cacc_bias + cvel ×* (cinert · cvel)` with its
    /// subtree's summed in, but not a root's into the world (whose is 0).
    pub cfrc_bias: Vec<SpatialVector>,

    // ==================== Forces in Generalized Coordinates ====================
    /// User-applied generalized forces (length `nv`).
    pub qfrc_applied: DVector<f64>,
    /// Coriolis + centrifugal + gravity bias forces (length `nv`).
    pub qfrc_bias: DVector<f64>,
    /// Passive forces (springs + dampers + gravcomp + fluid) (length `nv`).
    pub qfrc_passive: DVector<f64>,
    /// Passive spring forces (length `nv`), zeroed each step.
    /// Separated from `qfrc_passive` for independent `DISABLE_SPRING` gating.
    pub qfrc_spring: DVector<f64>,
    /// Passive damper forces (length `nv`), zeroed each step.
    /// Separated from `qfrc_passive` for independent `DISABLE_DAMPER` gating.
    pub qfrc_damper: DVector<f64>,
    /// Fluid forces (length `nv`), zeroed each step.
    /// Separated from `qfrc_passive` for derivative computation.
    pub qfrc_fluid: DVector<f64>,
    /// Gravity compensation forces (length `nv`), zeroed each step.
    /// Stored separately: a `jnt_actgravcomp` joint's goes to `qfrc_actuator`.
    pub qfrc_gravcomp: DVector<f64>,
    /// Constraint forces (contacts + joint limits) (length `nv`).
    pub qfrc_constraint: DVector<f64>,

    /// Per-joint limit force cache (length `njnt`).
    /// Populated by `mj_fwd_constraint()`. Contains the unsigned constraint force
    /// magnitude for each joint's active limit constraint. Zero when the joint is
    /// within its limits or is not limited.
    ///
    /// Extracted from `efc_force[]` by scanning for `mjCNSTR_LIMIT_JOINT` entries
    /// after the unified constraint solver runs. Cached per-joint to avoid
    /// re-scanning efc_force at sensor eval time.
    pub jnt_limit_frc: Vec<f64>,

    /// Per-tendon limit force cache (length `ntendon`).
    /// Populated by `mj_fwd_constraint()`. Contains the unsigned constraint force
    /// magnitude for each tendon's active limit constraint. Zero when the tendon
    /// is within its limits or is not limited.
    pub ten_limit_frc: Vec<f64>,

    // Cartesian forces (alternative input method)
    /// Force and torque applied to each body at its centre of mass, in the
    /// world frame (length `nbody`): MuJoCo's `xfrc_applied`, one
    /// [`BodyWrench`] per body.
    pub xfrc_applied: Vec<BodyWrench>,

    // ==================== Mass Matrix ====================
    /// Joint-space inertia matrix (`nv` x `nv`), both triangles filled, on
    /// MuJoCo's pattern: a simple dof's row holds its diagonal alone.
    pub qM: DMatrix<f64>,

    // ==================== The mass matrix's factor ====================
    /// `M = L'·D·L` on the mass matrix's pattern (MuJoCo `qLD`; layout
    /// `Model::M_*`, length `model.M_colind.len()`): row `i` holds `L`'s
    /// entries at `i`'s ancestors, then `D[i]` last (`data.qld_diag(model,
    /// i)`). Written by `mj_crba` through [`crate::mj_factor_m`]; solved
    /// with by [`crate::mj_solve_m`].
    pub qLD_data: Vec<f64>,
    /// `1 / D[i]` (MuJoCo `qLDiagInv`, length `nv`).
    pub qLD_diag_inv: Vec<f64>,
    /// Whether `qLD_data` holds a factor ([`crate::mj_factor_m`] sets it).
    pub qLD_valid: bool,
    /// `M − h·∂f/∂v` on the mass matrix's pattern, factored as `L'·D·L` by
    /// the implicitfast integrator, or `M + h·diag(damping)` by Euler with a
    /// damped dof (MuJoCo `qH`; layout `Model::M_*`, length
    /// `model.M_colind.len()`).
    pub qH: Vec<f64>,
    /// The inverse of `qH`'s diagonal factor (length `nv`; MuJoCo
    /// `qHDiagInv`).
    pub qHDiagInv: Vec<f64>,
    /// `M − h·∂f/∂v` on the pattern of the pairs of dofs on one branch,
    /// factored as `(U + I)·L` by the implicit integrator (MuJoCo `qLU`;
    /// layout `Model::D_*`, length `model.D_colind.len()`).
    pub qLU: Vec<f64>,

    // ==================== Body and Composite Inertia ====================
    /// Each body's inertia about its tree's subtree centre of mass, in the
    /// world's orientation (length `nbody`): MuJoCo's `cinert`, the 10-vector
    /// `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz, m·dx, m·dy, m·dz, m]` with `d` the
    /// body's centre of mass from that point, made by the position stage
    /// (`mj_comPos`); the world's is 0.
    pub cinert: Vec<[f64; 10]>,
    /// Each body's composite inertia, its subtree's, in `cinert`'s frame and
    /// layout (length `nbody`): MuJoCo's `crb`, made by `mj_crb` with the mass
    /// matrix; no root's is summed into the world's, which is 0.
    pub crb: Vec<[f64; 10]>,

    // ==================== Subtree Mass/COM/Velocity ====================
    /// Total mass of subtree rooted at each body (including the body itself).
    /// Computed during forward kinematics via backward pass.
    pub subtree_mass: Vec<f64>,
    /// Center of mass of subtree in world frame (length `nbody`).
    /// Computed during forward kinematics via backward pass.
    pub subtree_com: Vec<Vector3<f64>>,
    /// Linear velocity of subtree COM in world frame (length `nbody`).
    /// `subtree_linvel[0]` = whole-model COM velocity.
    /// Computed on demand by `mj_subtree_vel()`.
    pub subtree_linvel: Vec<Vector3<f64>>,
    /// Angular momentum of subtree about `subtree_com[b]` in world frame (length `nbody`).
    /// `subtree_angmom[0]` = total angular momentum about system COM.
    /// Computed on demand by `mj_subtree_vel()`.
    pub subtree_angmom: Vec<Vector3<f64>>,
    /// Lazy flag: `mj_subtree_vel()` has been called this step.
    /// Cleared at velocity stage start, set by `mj_subtree_vel()`.
    pub flg_subtreevel: bool,

    // ==================== Tendon State ====================
    /// Current tendon lengths (length `ntendon`).
    /// Computed from wrap path through kinematics; 0 for a tendon on trees
    /// that all sleep, while some tree sleeps (MuJoCo's `mj_tendon`; a
    /// tendon on no tree is computed).
    pub ten_length: Vec<f64>,
    /// Tendon velocities (length `ntendon`).
    /// Computed as J_tendon @ qvel (0 for a sleeping tendon, whose row is 0).
    pub ten_velocity: Vec<f64>,
    /// Tendon forces from the passive pass's spring and damper (length
    /// `ntendon`); 0 for a tendon it skips (asleep, or static while a tree
    /// sleeps), and for every tendon when it makes none (springs and dampers
    /// both disabled, or no dofs).
    pub ten_force: Vec<f64>,
    /// Tendon Jacobian: d(length)/d(qpos) (sparse, length varies).
    /// Maps tendon length changes to joint velocities.
    pub ten_J: Vec<DVector<f64>>,
    /// Each tendon's dof chain length, MuJoCo's sparse `ten_J_rownnz`: the
    /// dofs its Jacobian row spans whatever their values (a fixed tendon's
    /// joints'; the merged chains of a spatial tendon's segments' bodies).
    /// Filled at every size; the constraint rows read it at the sparse one
    /// ([`Model::is_sparse`]).
    pub ten_J_rownnz: Vec<usize>,
    /// Each tendon's dof chain, MuJoCo's sparse `ten_J_colind`: tendon `t`'s
    /// dofs in increasing order at `ten_J_colind[t·nv .. t·nv +
    /// ten_J_rownnz[t]]` (length `ntendon·nv`). Filled at every size; the
    /// tendon velocity reads it at the sparse one.
    pub ten_J_colind: Vec<usize>,

    /// Tendon wrap path point positions in world frame.
    /// Flat storage: `wrap_xpos[ten_wrapadr[t] .. ten_wrapadr[t] + ten_wrapnum[t]]`
    /// gives the ordered path points for tendon `t`.
    /// Allocated with capacity `nwrap * 2` (upper bound).
    pub wrap_xpos: Vec<Vector3<f64>>,

    /// Object marker for each wrap path point.
    /// -2 = pulley, -1 = site, >= 0 = geom id (tangent point on wrapping surface).
    /// Parallel to `wrap_xpos`.
    pub wrap_obj: Vec<i32>,

    /// Start index in `wrap_xpos`/`wrap_obj` for each tendon (length `ntendon`).
    pub ten_wrapadr: Vec<usize>,

    /// Number of path points for each tendon (length `ntendon`).
    pub ten_wrapnum: Vec<usize>,

    // ==================== Equality Constraint State ====================
    /// Equality constraint violation (length `neq` * max_dim).
    /// For Connect: 3D position error. For Weld: 6D pose error.
    pub eq_violation: Vec<f64>,
    /// Equality constraint forces (Lagrange multipliers).
    pub eq_force: Vec<f64>,

    // ==================== Contacts ====================
    /// The contacts (pre-allocated with capacity), in the order MuJoCo's
    /// `mj_collision` lists them: by body (or flex) pair, an explicit pair's
    /// contacts ahead of the broadphase's for the same bodies, each flex's
    /// collisions with itself last. A contact in the gap
    /// ([`Contact::is_excluded`]) is listed, and makes no constraint rows.
    pub contacts: Vec<Contact>,
    /// Number of contacts listed, those in the gap included (`contacts.len()`
    /// but tracked explicitly).
    pub ncon: usize,

    // ==================== Solver State ====================
    /// Iterations used in last constraint solve; solved island by island,
    /// the first 20 islands' summed, the islands MuJoCo counts (`mjNISLAND`);
    /// then noslip's sweeps.
    pub solver_niter: usize,
    /// The last constraint solve's nonzeros, as MuJoCo's `solver_nnz` counts
    /// them: Newton's Hessian (at the sparse size its factor's entries, twice
    /// under an elliptic cone, and the Hessian's count; `nv²` dense), CG's 0,
    /// PGS's `efc_AR`. Solved island by island, the first 20 islands' summed,
    /// as `solver_niter` sums them (MuJoCo keeps one per island). A solve with
    /// no rows leaves it, as MuJoCo's.
    pub solver_nnz: usize,
    // ==================== Unified Constraint System (Newton solver, §15) ====================
    // The rows are made in the position stage, their velocities and reference
    // accelerations in the velocity stage, `efc_b` and the forces by the
    // solve in the acceleration stage, as MuJoCo's.
    /// Friction loss component of qfrc_passive (length nv). Separated from
    /// qfrc_passive for Newton solver which treats friction loss as explicit
    /// constraint rows (§15.0 approach b).
    pub qfrc_frictionloss: DVector<f64>,

    /// Smooth unconstrained acceleration: M⁻¹·qfrc_smooth (length nv).
    /// Computed once per step by `compute_qacc_smooth()`, used by all solvers.
    pub qacc_smooth: DVector<f64>,
    /// Smooth unconstrained force: `((passive − bias) + applied) + actuator`,
    /// then `xfrc_applied` projected (length nv).
    /// Computed once per step by `compute_qacc_smooth()`, used by all solvers.
    pub qfrc_smooth: DVector<f64>,

    /// Constraint bias: J·qacc_smooth − aref (length nefc). Made when the
    /// solve starts, consumed by warmstart cost comparison (§15.8 INITIALIZE).
    /// Persists in Data for diagnostic access (matches MuJoCo's d->efc_b),
    /// but is NOT updated by the solver loop.
    pub efc_b: DVector<f64>,
    /// Unified constraint Jacobian (nefc × nv). Rows ordered: equality,
    /// friction loss, joint limits, tendon limits, contacts.
    pub efc_J: DMatrix<f64>,
    /// At the sparse size ([`Model::is_sparse`]) each row's dof chain length,
    /// MuJoCo's `efc_J_rownnz`: the dofs its sparse Jacobian row lists,
    /// whatever their values. Empty at the dense size.
    pub efc_J_rownnz: Vec<usize>,
    /// Where each row's chain starts in `efc_J_colind` (`efc_J_rowadr`).
    pub efc_J_rowadr: Vec<usize>,
    /// The rows' dof chains, each ascending (`efc_J_colind`); a row's values
    /// are `efc_J`'s at those columns.
    pub efc_J_colind: Vec<usize>,
    /// Per-row constraint type annotation.
    pub efc_type: Vec<ConstraintType>,
    /// Per-row constraint violation (penetration distance for contacts).
    pub efc_pos: Vec<f64>,
    /// Per-row margin (geom margin for contacts, 0 for non-contacts).
    pub efc_margin: Vec<f64>,
    /// Per-row constraint-space velocity: J·qvel.
    pub efc_vel: DVector<f64>,
    /// Per-row solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub efc_solref: Vec<[f64; 2]>,
    /// Per-row solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub efc_solimp: Vec<[f64; 5]>,
    /// Per-row diagonal approximation of A = J·M⁻¹·J^T (for regularization scaling).
    #[allow(non_snake_case)]
    pub efc_diagApprox: Vec<f64>,
    /// Per-row regularization R (constraint softness).
    #[allow(non_snake_case)]
    pub efc_R: Vec<f64>,
    /// Per-row D = 1/R (constraint stiffness, inverse of regularization).
    #[allow(non_snake_case)]
    pub efc_D: Vec<f64>,
    /// The rows' inverse inertia with their regularization, `J·M⁻¹·J' +
    /// diag(R)`, which the dual solvers read (PGS and noslip,
    /// [`Model::is_dual`]); made by the forward pass's position stage as
    /// MuJoCo's `efc_AR` (`mj_projectConstraint`), empty when no dual solver
    /// runs. Dense, `nefc × nefc` row by row; at the sparse size
    /// ([`Model::is_sparse`]) each row's values at [`Self::efc_AR_rowadr`],
    /// their columns in [`Self::efc_AR_colind`], ascending. Under the implicit
    /// spring-damper integrator (this crate's) it is made over `M_impl`
    /// instead, dense at either size, by the constraint stage; a dual solve
    /// under another integrator then makes it over `M` again.
    #[allow(non_snake_case)]
    pub efc_AR: Vec<f64>,
    /// `efc_AR`'s entries in each row at the sparse size; empty when it is dense.
    #[allow(non_snake_case)]
    pub efc_AR_rownnz: Vec<usize>,
    /// Where each row of `efc_AR` starts at the sparse size.
    #[allow(non_snake_case)]
    pub efc_AR_rowadr: Vec<usize>,
    /// Each sparse entry's column of `efc_AR`.
    #[allow(non_snake_case)]
    pub efc_AR_colind: Vec<usize>,
    /// Whether `efc_AR` was made over the implicit spring-damper integrator's
    /// `M_impl` (`project_implicit`), not over `M`.
    #[allow(non_snake_case)]
    pub(crate) efc_AR_implicit: bool,
    /// Per-row impedance value (from solimp sigmoid, in [dmin, dmax]).
    pub efc_imp: Vec<f64>,
    // Note: MuJoCo packs K, B, imp, and impP into a single `efc_KBIP[4*i+{0,1,2,3}]`
    // array. We decompose this: K and B are transient (used only during `aref`
    // computation, not stored); `imp` is stored as `efc_imp`; `impP` (the derivative
    // of impedance w.r.t. penetration distance) is omitted — it is computed and stored
    // by MuJoCo but never read by any MuJoCo subsystem (solvers, sensors, derivatives).
    // It exists solely for external API introspection. If external parity is needed,
    // Phase C can add `efc_impP: Vec<f64>`.
    /// Per-row reference acceleration (aref = -B·vel - K·imp·(pos-margin)).
    pub efc_aref: DVector<f64>,
    /// Per-row friction loss saturation value (R * floss for Huber threshold).
    pub efc_floss: Vec<f64>,
    /// Per-row friction coefficients. For contacts: [mu1, mu2, ...] from geom.
    /// For non-contacts: [0; 5].
    pub efc_mu: Vec<[f64; 5]>,
    /// Per-row condim of parent contact (for a pyramidal contact, its facet
    /// count; 1 for non-contact rows).
    pub efc_dim: Vec<usize>,
    /// Per-row source object index (joint ID for LimitJoint, tendon ID for
    /// LimitTendon, equality ID for Equality, contact index for Contact*,
    /// the dof for FrictionDof, the tendon for FrictionTendon).
    pub efc_id: Vec<usize>,

    // Solver output (written to Data in RECOVER after convergence)
    /// Per-row constraint state (Quadratic, Satisfied, LinearNeg/Pos, Cone).
    pub efc_state: Vec<ConstraintState>,
    /// Per-row constraint force (length nefc).
    pub efc_force: DVector<f64>,
    /// Per-row `J·qacc − aref` (length nefc): the primal solver's at its last
    /// iterate; after PGS, 0.
    pub efc_jar: DVector<f64>,
    /// Total cost (Gauss + constraint terms): the primal solver's; after PGS,
    /// 0.
    pub efc_cost: f64,
    /// Per-contact cone Hessian matrices (dim x dim). Indexed parallel to contacts.
    pub efc_cone_hessian: Vec<Option<DMatrix<f64>>>,
    /// Number of contacts in the Cone state, the primal solver's; after PGS,
    /// 0 (`efc_state` is then `dualState`'s).
    pub ncone: usize,
    /// Number of equality constraint rows (a flex equality's edge rows among
    /// them). These occupy `efc_*[0..ne)`.
    pub ne: usize,
    /// Number of friction loss constraint rows (DOF + tendon).
    /// These occupy `efc_*[ne..ne+nf)`.
    pub nf: usize,
    /// Whether the constraint solve made `qacc` this step: the primal
    /// solver's iterate (Newton, CG), or `dualFinish`'s after PGS or noslip. When true,
    /// the forward pass keeps it instead of making the acceleration from the
    /// forces.
    pub(crate) solver_qacc: bool,

    /// Per-iteration solver statistics, as MuJoCo keeps them: the first 200
    /// (`mjNSOLVER`) of a solve's iterations, or solved island by island of
    /// each island `solver_niter` counts, in island order; then noslip's
    /// sweeps while there are fewer than 200. CG and Newton fill all fields;
    /// PGS and noslip `improvement`, `nactive` and `nchange` (the others
    /// zeroed). Cleared with no rows.
    pub solver_stat: Vec<SolverStat>,

    // ==================== Sensors ====================
    /// Sensor data array (length `nsensordata`).
    /// Each sensor writes to `sensordata[sensor_adr[i]..sensor_adr[i]+sensor_dim[i]]`.
    pub sensordata: DVector<f64>,

    // ==================== Warnings (§41 S8b) ====================
    /// Per-warning statistics (matches MuJoCo's `mjData.warning`).
    pub warnings: [super::warning::WarningStat; super::warning::NUM_WARNINGS],

    // ==================== Energy (for debugging/validation) ====================
    /// Potential energy (gravity + springs).
    pub energy_potential: f64,
    /// Kinetic energy.
    pub energy_kinetic: f64,
    /// Total energy at the first forward pass that computes energy
    /// (`ENABLE_ENERGY`) after [`Model::make_data`] or [`Data::reset`]; `0.0`
    /// until then.
    ///
    /// The baseline for drift: `data.total_energy() - data.energy_initial`.
    /// Every reset clears it, an auto-reset on a bad `qpos`, `qvel` or `qacc`
    /// and [`Data::reset_to_keyframe`] included, so it is recorded again at the
    /// reset state; a value written here before that pass is overwritten by
    /// it. Not a MuJoCo field.
    pub energy_initial: f64,
    /// Whether [`Self::energy_initial`] has been recorded since `make_data` or
    /// the last reset.
    pub(crate) energy_initial_captured: bool,

    /// §52: Forward/inverse comparison (diagnostic, matches MuJoCo `solver_fwdinv[2]`).
    ///
    /// - `[0]`: Constraint discrepancy — `‖qfrc_constraint - its inverse‖`, the change in the
    ///   constraint force when it is remade from `qacc`.
    /// - `[1]`: Applied force discrepancy — `‖qfrc_inverse - (qfrc_applied + qfrc_actuator + J^T*xfrc)‖`.
    ///
    /// Written by `step` and `step2` after their forward pass when `ENABLE_FWDINV` is set (both
    /// 0 with no constraint rows), as MuJoCo's `mj_step` and `mj_step2`; a forward pass alone
    /// leaves it. `[0.0, 0.0]` from `make_data`.
    pub solver_fwdinv: [f64; 2],

    // ==================== Sleep State (§16.1) ====================
    /// Per-tree sleep timer (length `ntree`).
    /// `< 0`: Tree is awake. Countdown from `-(1 + MIN_AWAKE)` toward `-1`.
    /// `≥ 0`: Tree is asleep (self-link in Phase A).
    pub tree_asleep: Vec<i32>,
    /// Per-tree awake flag for fast branching (length `ntree`).
    pub tree_awake: Vec<bool>,
    /// Per-body sleep state for efficient per-body queries (length `nbody`).
    pub body_sleep_state: Vec<SleepState>,
    /// Number of awake trees (diagnostics / early-exit).
    pub ntree_awake: usize,
    /// Number of awake DOFs (diagnostics / performance monitoring).
    pub nv_awake: usize,

    // ==================== Awake-Index Indirection (§16.17) ====================
    /// Sorted indices of awake + static bodies (length ≤ nbody).
    /// Used for cache-friendly iteration in FK, velocity kinematics, etc.
    pub body_awake_ind: Vec<usize>,
    /// Number of entries in `body_awake_ind`.
    pub nbody_awake: usize,
    /// Sorted indices of bodies whose parent is awake or static (length ≤ nbody).
    /// Used for backward-pass loops (subtree COM, RNE).
    pub parent_awake_ind: Vec<usize>,
    /// Number of entries in `parent_awake_ind`.
    pub nparent_awake: usize,
    /// Sorted indices of awake DOFs (length ≤ nv).
    /// Used for velocity integration, CRBA, force accumulation.
    pub dof_awake_ind: Vec<usize>,

    // ==================== Island Discovery (§16.11) ====================
    /// Number of constraint islands discovered this step.
    pub nisland: usize,
    /// Island index for each tree. -1 if unconstrained singleton. Length: ntree.
    pub tree_island: Vec<i32>,
    /// Number of trees per island. Length: ≤ ntree.
    pub island_ntree: Vec<usize>,
    /// Start index in `map_itree2tree` for each island. Length: ≤ ntree.
    pub island_itreeadr: Vec<usize>,
    /// Packed tree indices grouped by island. Length: ntree.
    pub map_itree2tree: Vec<usize>,
    /// Island index for each DOF. -1 if unconstrained. Length: nv.
    pub dof_island: Vec<i32>,
    /// Number of DOFs per island. Length: ≤ ntree.
    pub island_nv: Vec<usize>,
    /// Start index in `map_idof2dof` for each island. Length: ≤ ntree.
    pub island_idofadr: Vec<usize>,
    /// DOF → its index in the island-ordered DOF list: each island's DOFs in
    /// island order, then the DOFs in no island. Length: nv.
    pub map_dof2idof: Vec<i32>,
    /// Island-ordered DOF index → DOF (the inverse of `map_dof2idof`).
    /// Length: nv.
    pub map_idof2dof: Vec<usize>,
    /// Island index for each constraint row. Resized per step.
    pub efc_island: Vec<i32>,
    /// Per-island constraint row count. Length: ≤ ntree.
    pub island_nefc: Vec<usize>,
    /// Start index in `map_iefc2efc` for each island. Length: ≤ ntree.
    pub island_iefcadr: Vec<usize>,
    /// Constraint row → its index in the island-ordered row list (each
    /// island's rows in island order). Resized per step.
    pub map_efc2iefc: Vec<i32>,
    /// Island-ordered row index → constraint row. Resized per step.
    pub map_iefc2efc: Vec<usize>,
    /// Island assignment for each contact. Length: data.contacts.len(). Resized per step.
    /// -1 = not in any island (e.g., contact between two world-body geoms).
    pub contact_island: Vec<i32>,

    // ==================== qpos Change Detection (§16.15) ====================
    /// Per-tree dirty flag set by the kinematics when a sleeping body's
    /// xpos/xquat changed; `mj_wake` reads and clears it. Length: ntree.
    pub tree_qpos_dirty: Vec<bool>,

    // ==================== Time ====================
    /// Simulation time in seconds.
    pub time: f64,

    // ==================== Scratch Buffers ====================
    /// Scratch matrix for the implicit spring-damper integrator:
    /// `M + h·D + h²·K`, then its Cholesky factor.
    /// Pre-allocated to avoid O(n²) allocation per step.
    pub scratch_m_impl: DMatrix<f64>,
    /// Scratch vector for force accumulation (length `nv`).
    pub scratch_force: DVector<f64>,
    /// Scratch vector for RHS of linear solves (length `nv`).
    pub scratch_rhs: DVector<f64>,
    /// Scratch vector for new velocity in implicit solve (length `nv`).
    /// Holds the `v_new` ImplicitSpringDamper's acceleration stage solves for,
    /// from which it computes `qacc = (v_new - v_old) / h`.
    pub scratch_v_new: DVector<f64>,
    /// The acceleration Implicit and ImplicitFast advance `qvel` with,
    /// `(M − h·∂f/∂v)⁻¹ (qfrc_smooth + qfrc_constraint)` (length `nv`),
    /// written by `integrate`. MuJoCo keeps it in a stack local of
    /// `mj_implicitSkip` (`engine_forward.c:1134`).
    pub(crate) qacc_implicit: DVector<f64>,

    // ==================== RK4 Scratch Buffers ====================
    // State and rate buffers for 4-stage Runge-Kutta integration.
    // Allocated in make_data().
    /// Saved initial position for RK4: `X[0].qpos` (length nq).
    /// Read at every stage (step 2c) and the final advance (step 4).
    pub rk4_qpos_saved: DVector<f64>,

    /// Scratch position for the current RK4 stage (length nq).
    /// Written at step 2c, copied to data.qpos at step 2e, then overwritten
    /// next iteration. Intermediate positions are not needed for the final
    /// B-weight combination (which only sums velocities and accelerations).
    pub rk4_qpos_stage: DVector<f64>,

    /// RK4 stage velocities: `X[i].qvel` (4 buffers, each length nv).
    /// All 4 are needed for the final B-weight combination in step 3.
    pub rk4_qvel: [DVector<f64>; 4],

    /// RK4 stage accelerations: `F[i].qacc` (4 buffers, each length nv).
    /// All 4 are needed for the final B-weight combination in step 3.
    pub rk4_qacc: [DVector<f64>; 4],

    /// Weighted velocity sum for manifold position integration (length nv).
    pub rk4_dX_vel: DVector<f64>,

    /// Weighted acceleration sum for velocity update (length nv).
    pub rk4_dX_acc: DVector<f64>,

    /// RK4 saved activation state (length na). Stores initial `act` before RK4 stages.
    pub rk4_act_saved: DVector<f64>,

    /// RK4 stage activation derivatives: `act_dot` at each stage (4 buffers, each length na).
    pub rk4_act_dot: [DVector<f64>; 4],

    /// RK4: the dofs of the trees asleep at the step's start (length nv),
    /// held at the start state through the stages and the advance until a
    /// stage's forward pass wakes their tree (registry `D-RK4-SLEEP`).
    pub(crate) rk4_dof_asleep: Vec<bool>,

    // ==================== Derivative Scratch Buffers ====================
    /// Analytical derivative of smooth forces w.r.t. velocity: ∂(qfrc_smooth)/∂qvel.
    /// Dense nv × nv matrix. Populated by `mjd_smooth_vel()`.
    ///
    /// Components:
    ///   ∂(qfrc_passive)/∂qvel  = the terms `mjd_passive_vel` adds
    ///   ∂(qfrc_actuator)/∂qvel = affine velocity-dependent gain/bias terms
    ///   −∂(qfrc_bias)/∂qvel    = −C(q,v) (Coriolis matrix)
    ///
    /// MuJoCo equivalent: `mjData.qDeriv` (sparse nv×nv). Dense here because
    /// nv < 100 for target use cases.
    #[allow(non_snake_case)]
    pub qDeriv: DMatrix<f64>,

    /// `mjd_rne_vel()`'s scratch: each body's velocity `cvel` differentiated in
    /// `qvel` (length `nbody`, each 6 × nv, a column per dof), about its tree's
    /// subtree centre of mass; written at the columns of the dofs of the
    /// body's ancestors and subtree only, and a sleeping body's left as the
    /// last call made it.
    #[allow(non_snake_case)]
    pub deriv_Dcvel: Vec<DMatrix<f64>>,
    /// The same for each body's bias acceleration.
    #[allow(non_snake_case)]
    pub deriv_Dcacc: Vec<DMatrix<f64>>,
    /// The same for each body's bias force, its subtree's summed in (none
    /// into a body welded to the world, as MuJoCo's).
    #[allow(non_snake_case)]
    pub deriv_Dcfrc: Vec<DMatrix<f64>>,

    // ==================== Position Derivative Scratch Buffers ====================
    /// Analytical derivative of smooth forces w.r.t. position: ∂(qfrc_smooth)/∂qpos.
    /// Dense nv × nv matrix. Populated by `mjd_smooth_pos()`.
    ///
    /// Components:
    ///   ∂(qfrc_passive)/∂qpos  = joint spring stiffness + tendon spring J^T·k·J
    ///   ∂(qfrc_actuator)/∂qpos = gain/bias length derivatives via moment arm
    ///   −∂(RNEA(q,v,qacc))/∂qpos = position chain rule through kinematic tree
    ///
    /// CortenForge extension — MuJoCo has no equivalent (uses FD for position columns).
    #[allow(non_snake_case)]
    pub qDeriv_pos: DMatrix<f64>,

    /// Scratch Jacobian of each body's velocity about its origin (the
    /// body-origin view, not `cvel`) in `qpos` (length `nbody`, each 6 × nv).
    /// Used by `mjd_rne_pos()` for position chain-rule propagation.
    #[allow(non_snake_case)]
    pub deriv_Dcvel_pos: Vec<DMatrix<f64>>,
    /// Scratch Jacobian of each body's acceleration about its origin, the
    /// full acceleration (`qacc` included, not just the bias), in `qpos`
    /// (length `nbody`, each 6 × nv), by `mjd_rne_pos()`.
    #[allow(non_snake_case)]
    pub deriv_Dcacc_pos: Vec<DMatrix<f64>>,
    /// Scratch Jacobian of each body's force about its origin in `qpos`
    /// (length `nbody`, each 6 × nv), by `mjd_rne_pos()`.
    #[allow(non_snake_case)]
    pub deriv_Dcfrc_pos: Vec<DMatrix<f64>>,

    // ==================== Inverse Dynamics (§52) ====================
    /// Inverse dynamics result: generalized forces that produce current `qacc`.
    /// Computed by `inverse()`:
    /// `qfrc_inverse = M * qacc + qfrc_bias - qfrc_passive - qfrc_constraint`.
    /// Length `nv`.
    pub qfrc_inverse: DVector<f64>,

    // ==================== Body Force Accumulators (§51) ====================
    /// Each body's acceleration `[angular; linear]` (length `nbody`) in
    /// `cvel`'s frame, made by `mj_body_accumulators()` (MuJoCo's
    /// `mj_rnePostConstraint`): its parent's plus `cdof_dot · qvel + cdof ·
    /// qacc`; the world's `[0, 0, 0, −gravity]` (0 with gravity disabled).
    pub cacc: Vec<SpatialVector>,
    /// Each body's internal force `[torque; force]` in `cvel`'s frame, its
    /// subtree's `cinert · cacc + cvel ×* (cinert · cvel) − cfrc_ext` (length
    /// `nbody`); the world's sums its roots', each moved to the world's
    /// reference point `subtree_com[0]` (registry `D-WORLD-CFRC-INT`).
    pub cfrc_int: Vec<SpatialVector>,
    /// Each body's external force `[torque; force]` in `cvel`'s frame (length
    /// `nbody`, MuJoCo's `cfrc_ext`, unlike `xfrc_applied`'s layout): its
    /// applied wrench and its contact (but not a flex's), connect and weld
    /// forces; the world's is 0.
    pub cfrc_ext: Vec<SpatialVector>,
    /// Lazy flag: `mj_body_accumulators()` has been called this step.
    /// Cleared after constraint solve (before sensors), set by
    /// `mj_body_accumulators()`. Mirrors MuJoCo's `flg_rnepost`.
    pub flg_rnepost: bool,

    // ==================== Cached Body Effective Mass/Inertia ====================
    // These are extracted from the mass matrix diagonal during forward() and cached
    // for use by constraint force limiting. This avoids O(joints) traversal per constraint.
    /// Minimum translational mass for each body (length `nbody`).
    /// Extracted from qM diagonal for linear DOFs (free joint indices 0-2, slide joints).
    /// World body (index 0) has value `f64::INFINITY`.
    pub body_min_mass: Vec<f64>,

    /// Minimum rotational inertia for each body (length `nbody`).
    /// Extracted from qM diagonal for angular DOFs (free joint 3-5, ball 0-2, hinge).
    /// World body (index 0) has value `f64::INFINITY`.
    pub body_min_inertia: Vec<f64>,

    // ==================== Plugin State (§66) ====================
    /// Mutable plugin state vector (length `npluginstate`).
    /// Each plugin instance owns a contiguous slice at
    /// `plugin_state[stateadr..stateadr+statenum]`.
    pub plugin_state: Vec<f64>,
    /// Plugin-managed data (type-erased). Length: `nplugin`.
    /// Plugins can store arbitrary data here via `init()`.
    ///
    /// A clone of this `Data` has `None` in every entry, and so has a
    /// finite-difference scratch copy: there is no plugin copy hook, where
    /// MuJoCo's `mj_copyData` calls each plugin's `copy` (MuJoCo 3.5.0
    /// `engine_io.c:1239-1246`).
    pub plugin_data: Vec<Option<Box<dyn std::any::Any + Send + Sync>>>,
}

#[allow(non_snake_case)] // qM, qLD matches MuJoCo naming convention
impl Clone for Data {
    fn clone(&self) -> Self {
        Self {
            // Generalized coordinates
            qpos: self.qpos.clone(),
            qvel: self.qvel.clone(),
            qacc: self.qacc.clone(),
            qacc_warmstart: self.qacc_warmstart.clone(),
            // Control / Actuation
            ctrl: self.ctrl.clone(),
            act: self.act.clone(),
            qfrc_actuator: self.qfrc_actuator.clone(),
            actuator_length: self.actuator_length.clone(),
            actuator_velocity: self.actuator_velocity.clone(),
            actuator_force: self.actuator_force.clone(),
            actuator_moment: self.actuator_moment.clone(),
            actuator_moment_empty: self.actuator_moment_empty.clone(),
            act_dot: self.act_dot.clone(),
            history: self.history.clone(),
            // Mocap bodies
            mocap_pos: self.mocap_pos.clone(),
            mocap_quat: self.mocap_quat.clone(),
            // Computed body states
            xpos: self.xpos.clone(),
            xquat: self.xquat.clone(),
            xmat: self.xmat.clone(),
            xipos: self.xipos.clone(),
            ximat: self.ximat.clone(),
            geom_xpos: self.geom_xpos.clone(),
            geom_xmat: self.geom_xmat.clone(),
            site_xpos: self.site_xpos.clone(),
            site_xmat: self.site_xmat.clone(),
            site_xquat: self.site_xquat.clone(),
            // Flex vertex poses
            flexvert_xpos: self.flexvert_xpos.clone(),
            // Flex edge pre-computed fields
            flexedge_length: self.flexedge_length.clone(),
            flexedge_velocity: self.flexedge_velocity.clone(),
            flexelem_aabb: self.flexelem_aabb.clone(),
            bvh_aabb_dyn: self.bvh_aabb_dyn.clone(),
            flexedge_J: self.flexedge_J.clone(),
            xanchor: self.xanchor.clone(),
            xaxis: self.xaxis.clone(),
            // Velocities
            cvel: self.cvel.clone(),
            cdof: self.cdof.clone(),
            cdof_dot: self.cdof_dot.clone(),
            // RNE intermediate
            cacc_bias: self.cacc_bias.clone(),
            cfrc_bias: self.cfrc_bias.clone(),
            // Forces
            qfrc_applied: self.qfrc_applied.clone(),
            qfrc_bias: self.qfrc_bias.clone(),
            qfrc_passive: self.qfrc_passive.clone(),
            qfrc_spring: self.qfrc_spring.clone(),
            qfrc_damper: self.qfrc_damper.clone(),
            qfrc_fluid: self.qfrc_fluid.clone(),
            qfrc_gravcomp: self.qfrc_gravcomp.clone(),
            qfrc_constraint: self.qfrc_constraint.clone(),
            jnt_limit_frc: self.jnt_limit_frc.clone(),
            ten_limit_frc: self.ten_limit_frc.clone(),
            xfrc_applied: self.xfrc_applied.clone(),
            // Mass matrix
            qM: self.qM.clone(),
            // Sparse factorization
            qLD_data: self.qLD_data.clone(),
            qLD_diag_inv: self.qLD_diag_inv.clone(),
            qLD_valid: self.qLD_valid,
            qH: self.qH.clone(),
            qHDiagInv: self.qHDiagInv.clone(),
            qLU: self.qLU.clone(),
            // Body/composite inertia
            cinert: self.cinert.clone(),
            crb: self.crb.clone(),
            // Subtree mass/COM/velocity
            subtree_mass: self.subtree_mass.clone(),
            subtree_com: self.subtree_com.clone(),
            subtree_linvel: self.subtree_linvel.clone(),
            subtree_angmom: self.subtree_angmom.clone(),
            flg_subtreevel: self.flg_subtreevel,
            // Tendon state
            ten_length: self.ten_length.clone(),
            ten_velocity: self.ten_velocity.clone(),
            ten_force: self.ten_force.clone(),
            ten_J: self.ten_J.clone(),
            ten_J_rownnz: self.ten_J_rownnz.clone(),
            ten_J_colind: self.ten_J_colind.clone(),
            // Tendon wrap visualization
            wrap_xpos: self.wrap_xpos.clone(),
            wrap_obj: self.wrap_obj.clone(),
            ten_wrapadr: self.ten_wrapadr.clone(),
            ten_wrapnum: self.ten_wrapnum.clone(),
            // Equality constraints
            eq_violation: self.eq_violation.clone(),
            eq_force: self.eq_force.clone(),
            // Contacts
            contacts: self.contacts.clone(),
            ncon: self.ncon,
            // Solver state
            solver_niter: self.solver_niter,
            solver_nnz: self.solver_nnz,
            // Unified constraint system (Newton solver)
            qfrc_frictionloss: self.qfrc_frictionloss.clone(),
            qacc_smooth: self.qacc_smooth.clone(),
            qfrc_smooth: self.qfrc_smooth.clone(),
            efc_b: self.efc_b.clone(),
            efc_J: self.efc_J.clone(),
            efc_J_rownnz: self.efc_J_rownnz.clone(),
            efc_J_rowadr: self.efc_J_rowadr.clone(),
            efc_J_colind: self.efc_J_colind.clone(),
            efc_type: self.efc_type.clone(),
            efc_pos: self.efc_pos.clone(),
            efc_margin: self.efc_margin.clone(),
            efc_vel: self.efc_vel.clone(),
            efc_solref: self.efc_solref.clone(),
            efc_solimp: self.efc_solimp.clone(),
            efc_diagApprox: self.efc_diagApprox.clone(),
            efc_R: self.efc_R.clone(),
            efc_D: self.efc_D.clone(),
            efc_AR: self.efc_AR.clone(),
            efc_AR_rownnz: self.efc_AR_rownnz.clone(),
            efc_AR_rowadr: self.efc_AR_rowadr.clone(),
            efc_AR_colind: self.efc_AR_colind.clone(),
            efc_AR_implicit: self.efc_AR_implicit,
            efc_imp: self.efc_imp.clone(),
            efc_aref: self.efc_aref.clone(),
            efc_floss: self.efc_floss.clone(),
            efc_mu: self.efc_mu.clone(),
            efc_dim: self.efc_dim.clone(),
            efc_id: self.efc_id.clone(),
            efc_state: self.efc_state.clone(),
            efc_force: self.efc_force.clone(),
            efc_jar: self.efc_jar.clone(),
            efc_cost: self.efc_cost,
            efc_cone_hessian: self.efc_cone_hessian.clone(),
            ncone: self.ncone,
            ne: self.ne,
            nf: self.nf,
            solver_qacc: self.solver_qacc,
            solver_stat: self.solver_stat.clone(),
            // Sensors
            sensordata: self.sensordata.clone(),
            // Warnings
            warnings: self.warnings,
            // Energy
            energy_potential: self.energy_potential,
            energy_kinetic: self.energy_kinetic,
            energy_initial: self.energy_initial,
            energy_initial_captured: self.energy_initial_captured,
            solver_fwdinv: self.solver_fwdinv,
            // Sleep state
            tree_asleep: self.tree_asleep.clone(),
            tree_awake: self.tree_awake.clone(),
            body_sleep_state: self.body_sleep_state.clone(),
            ntree_awake: self.ntree_awake,
            nv_awake: self.nv_awake,
            // Awake-index indirection (§16.17)
            body_awake_ind: self.body_awake_ind.clone(),
            nbody_awake: self.nbody_awake,
            parent_awake_ind: self.parent_awake_ind.clone(),
            nparent_awake: self.nparent_awake,
            dof_awake_ind: self.dof_awake_ind.clone(),
            // Island discovery (§16.11)
            nisland: self.nisland,
            tree_island: self.tree_island.clone(),
            island_ntree: self.island_ntree.clone(),
            island_itreeadr: self.island_itreeadr.clone(),
            map_itree2tree: self.map_itree2tree.clone(),
            dof_island: self.dof_island.clone(),
            island_nv: self.island_nv.clone(),
            island_idofadr: self.island_idofadr.clone(),
            map_dof2idof: self.map_dof2idof.clone(),
            map_idof2dof: self.map_idof2dof.clone(),
            efc_island: self.efc_island.clone(),
            island_nefc: self.island_nefc.clone(),
            island_iefcadr: self.island_iefcadr.clone(),
            map_efc2iefc: self.map_efc2iefc.clone(),
            map_iefc2efc: self.map_iefc2efc.clone(),
            contact_island: self.contact_island.clone(),
            // qpos change detection
            tree_qpos_dirty: self.tree_qpos_dirty.clone(),
            // Time
            time: self.time,
            // Scratch buffers
            scratch_m_impl: self.scratch_m_impl.clone(),
            scratch_force: self.scratch_force.clone(),
            scratch_rhs: self.scratch_rhs.clone(),
            scratch_v_new: self.scratch_v_new.clone(),
            qacc_implicit: self.qacc_implicit.clone(),
            // RK4 scratch
            rk4_qpos_saved: self.rk4_qpos_saved.clone(),
            rk4_qpos_stage: self.rk4_qpos_stage.clone(),
            rk4_qvel: self.rk4_qvel.clone(),
            rk4_qacc: self.rk4_qacc.clone(),
            rk4_dX_vel: self.rk4_dX_vel.clone(),
            rk4_dX_acc: self.rk4_dX_acc.clone(),
            rk4_act_saved: self.rk4_act_saved.clone(),
            rk4_act_dot: self.rk4_act_dot.clone(),
            rk4_dof_asleep: self.rk4_dof_asleep.clone(),
            // Derivative scratch buffers
            qDeriv: self.qDeriv.clone(),
            deriv_Dcvel: self.deriv_Dcvel.clone(),
            deriv_Dcacc: self.deriv_Dcacc.clone(),
            deriv_Dcfrc: self.deriv_Dcfrc.clone(),
            // Position derivative scratch buffers
            qDeriv_pos: self.qDeriv_pos.clone(),
            deriv_Dcvel_pos: self.deriv_Dcvel_pos.clone(),
            deriv_Dcacc_pos: self.deriv_Dcacc_pos.clone(),
            deriv_Dcfrc_pos: self.deriv_Dcfrc_pos.clone(),
            // Inverse dynamics (§52)
            qfrc_inverse: self.qfrc_inverse.clone(),
            // Body force accumulators (§51)
            cacc: self.cacc.clone(),
            cfrc_int: self.cfrc_int.clone(),
            cfrc_ext: self.cfrc_ext.clone(),
            flg_rnepost: self.flg_rnepost,
            // Cached body mass/inertia
            body_min_mass: self.body_min_mass.clone(),
            body_min_inertia: self.body_min_inertia.clone(),
            // §66: Plugin state (shallow clone — plugin_data not cloned)
            plugin_state: self.plugin_state.clone(),
            plugin_data: (0..self.plugin_data.len()).map(|_| None).collect(),
        }
    }
}

#[allow(non_snake_case)] // qLD matches MuJoCo naming convention
impl Data {
    /// Read the diagonal entry `D\[i,i\]` of the mass matrix's factor, the
    /// last entry of row `i` (`Model::M_*`).
    #[inline]
    #[must_use]
    pub fn qld_diag(&self, model: &Model, i: usize) -> f64 {
        self.qLD_data[model.M_rowadr[i] + model.M_rownnz[i] - 1]
    }

    /// Typed accessor for warning statistics.
    #[inline]
    pub fn warning_mut(&mut self, w: super::warning::Warning) -> &mut super::warning::WarningStat {
        &mut self.warnings[w as usize]
    }

    /// Returns true if any NaN/divergence warning fired since last clear.
    ///
    /// NOTE: This detects bad-state *events*, not necessarily resets.
    /// When `DISABLE_AUTORESET` is set, warnings still fire but no
    /// reset occurs. To distinguish: check `DISABLE_AUTORESET` flag
    /// state alongside this method. When autoreset is enabled (default),
    /// `divergence_detected() == true` implies a reset happened.
    #[must_use]
    pub fn divergence_detected(&self) -> bool {
        self.warnings[super::warning::Warning::BadQpos as usize].count > 0
            || self.warnings[super::warning::Warning::BadQvel as usize].count > 0
            || self.warnings[super::warning::Warning::BadQacc as usize].count > 0
    }

    // ==================== Convenience State Accessors ====================

    /// Joint position slice (length depends on joint type: 1 for hinge/slide,
    /// 4 for ball, 7 for free).
    ///
    /// # Panics
    ///
    /// Panics if `joint_id >= model.njnt`.
    #[inline]
    #[must_use]
    pub fn joint_qpos(&self, model: &Model, joint_id: usize) -> &[f64] {
        let start = model.jnt_qpos_adr[joint_id];
        let len = model.jnt_type[joint_id].nq();
        &self.qpos.as_slice()[start..start + len]
    }

    /// Mutable joint position slice.
    ///
    /// # Panics
    ///
    /// Panics if `joint_id >= model.njnt`.
    #[inline]
    pub fn joint_qpos_mut(&mut self, model: &Model, joint_id: usize) -> &mut [f64] {
        let start = model.jnt_qpos_adr[joint_id];
        let len = model.jnt_type[joint_id].nq();
        &mut self.qpos.as_mut_slice()[start..start + len]
    }

    /// Joint velocity slice (length: 1 for hinge/slide, 3 for ball, 6 for free).
    ///
    /// # Panics
    ///
    /// Panics if `joint_id >= model.njnt`.
    #[inline]
    #[must_use]
    pub fn joint_qvel(&self, model: &Model, joint_id: usize) -> &[f64] {
        let start = model.jnt_dof_adr[joint_id];
        let len = model.jnt_type[joint_id].nv();
        &self.qvel.as_slice()[start..start + len]
    }

    /// Mutable joint velocity slice.
    ///
    /// # Panics
    ///
    /// Panics if `joint_id >= model.njnt`.
    #[inline]
    pub fn joint_qvel_mut(&mut self, model: &Model, joint_id: usize) -> &mut [f64] {
        let start = model.jnt_dof_adr[joint_id];
        let len = model.jnt_type[joint_id].nv();
        &mut self.qvel.as_mut_slice()[start..start + len]
    }

    /// Sensor data slice (length = `model.sensor_dim[sensor_id]`).
    ///
    /// # Panics
    ///
    /// Panics if `sensor_id >= model.nsensor`.
    #[inline]
    #[must_use]
    pub fn sensor_data(&self, model: &Model, sensor_id: usize) -> &[f64] {
        let start = model.sensor_adr[sensor_id];
        let len = model.sensor_dim[sensor_id];
        &self.sensordata.as_slice()[start..start + len]
    }

    /// Read the first element of a named sensor, returning `None` if the
    /// sensor name is not found.
    ///
    /// Most sensors (`jointpos`, `actuatorfrc`, etc.) are 1D — this covers
    /// the common case. For multi-dimensional sensors, use
    /// `model.sensor_id(name)` + `data.sensor_data(model, id)`.
    ///
    /// **Performance:** O(hash lookup). Use index-based `sensor_data()`
    /// in tight loops.
    #[inline]
    #[must_use]
    pub fn sensor_scalar(&self, model: &Model, name: &str) -> Option<f64> {
        let id = model.sensor_name_to_id.get(name).copied()?;
        self.sensor_data(model, id).first().copied()
    }

    /// Set `ctrl[i]`, no-op if `i` is out of range.
    #[inline]
    pub fn set_ctrl(&mut self, i: usize, value: f64) {
        if i < self.ctrl.len() {
            self.ctrl[i] = value;
        }
    }

    /// Read `actuator_moment[actuator_idx][dof_idx]`, returning `0.0` if
    /// either index is out of range. The nested `Vec<DVector>` makes manual
    /// bounds checking particularly noisy — this flattens it to one call.
    #[inline]
    #[must_use]
    pub fn actuator_moment_val(&self, actuator_idx: usize, dof_idx: usize) -> f64 {
        self.actuator_moment
            .get(actuator_idx)
            .and_then(|row| row.get(dof_idx).copied())
            .unwrap_or(0.0)
    }

    // ==================== Contact Queries ====================

    /// Count the contacts involving a specific geom, those in the gap
    /// included.
    #[must_use]
    pub fn contacts_involving_geom(&self, geom_id: usize) -> usize {
        self.contacts
            .iter()
            .filter(|c| c.geom.contains(&Some(geom_id)))
            .count()
    }

    /// Count the contacts between two specific geoms (order-agnostic), those
    /// in the gap included.
    #[must_use]
    pub fn contacts_between_geoms(&self, geom1: usize, geom2: usize) -> usize {
        self.contacts
            .iter()
            .filter(|c| {
                c.geom == [Some(geom1), Some(geom2)] || c.geom == [Some(geom2), Some(geom1)]
            })
            .count()
    }

    /// Count the contacts between two bodies (order-agnostic), those in the
    /// gap included.
    ///
    /// Each side's body is a geom's body or a flex vertex's own body
    /// ([`Contact::bodies`]); a contact with a flex element on a side counts
    /// for no pair.
    #[must_use]
    pub fn contacts_between_bodies(&self, model: &Model, body1: usize, body2: usize) -> usize {
        self.contacts
            .iter()
            .filter(|c| match c.bodies(model) {
                [Some(b1), Some(b2)] => {
                    (b1 == body1 && b2 == body2) || (b1 == body2 && b2 == body1)
                }
                _ => false,
            })
            .count()
    }

    // ====================================================================

    /// Reset to the `Data` [`Model::make_data`] makes: every field as it
    /// allocates it (`qpos0`, the mocap bodies' poses, the history buffers'
    /// timestamps and so on), the trees that start asleep with their
    /// kinematics computed and put to sleep, and each plugin's `reset`, run on
    /// the plugin state the `Data` had. `plugin_data` is kept.
    ///
    /// # MuJoCo equivalence
    ///
    /// `mj_resetData`: `_resetData` zeroes the whole `mjData` (MuJoCo 3.5.0
    /// `engine_io.c:1354`), keeps the plugin state and data, and calls each
    /// plugin's `reset` (`:1528-1541`). The `Data` is rebuilt rather than
    /// cleared field by field, so a field added to `Data` is reset too. With
    /// sleep enabled and a tree whose policy is `Init`, a forward pass runs
    /// and those trees are put to sleep, as in MuJoCo. With sleep enabled and
    /// no such tree, MuJoCo computes the kinematics, centres of mass, cameras
    /// and tendons (`engine_io.c:1453-1458`); this computes none of them
    /// (whether anything reads them before the first forward pass: not
    /// measured).
    ///
    /// # Panics
    /// With the [`ResetError`]'s message where [`Data::try_reset`] returns it.
    // The documented panic: `try_reset` is the non-panicking form.
    #[allow(clippy::panic)]
    pub fn reset(&mut self, model: &Model) {
        self.try_reset(model).unwrap_or_else(|e| panic!("{e}"));
    }

    /// [`Data::reset`], or the reason it cannot be made, leaving `self` as it
    /// was (its plugin state as a refused reset's forward pass left it).
    ///
    /// # Errors
    /// [`ResetError::InvalidTimestep`] when the model has history buffers and
    /// a timestep that is not positive; [`ResetError::DelayedUserSensor`]
    /// when a user or plugin sensor has a delay; [`ResetError::InitSleep`]
    /// when a tree whose policy is `Init` cannot be put to sleep, and
    /// [`ResetError::InitForward`] when the forward pass before that fails.
    pub fn try_reset(&mut self, model: &Model) -> Result<(), ResetError> {
        if let Some(refusal) = model.history_refusal() {
            return Err(refusal.into());
        }
        Ok(self.reset_checked(model)?)
    }

    /// [`Data::try_reset`] after its history checks.
    pub(crate) fn reset_checked(&mut self, model: &Model) -> Result<(), InitSleepRefusal> {
        let mut fresh = model.allocate_data();
        std::mem::swap(&mut fresh.plugin_state, &mut self.plugin_state);
        std::mem::swap(&mut fresh.plugin_data, &mut self.plugin_data);
        if let Err(refusal) = model.start_sleep(&mut fresh) {
            std::mem::swap(&mut fresh.plugin_state, &mut self.plugin_state);
            std::mem::swap(&mut fresh.plugin_data, &mut self.plugin_data);
            return Err(refusal);
        }
        *self = fresh;
        self.reset_plugins(model);
        Ok(())
    }

    /// Run each plugin's `reset` on its slice of `plugin_state`.
    pub(crate) fn reset_plugins(&mut self, model: &Model) {
        for i in 0..model.nplugin {
            let state =
                model.plugin_stateadr[i]..model.plugin_stateadr[i] + model.plugin_statenum[i];
            model.plugin_objects[i].reset(model, &mut self.plugin_state[state], i);
        }
    }

    /// Reset to keyframe `keyframe_idx`: [`Data::reset`], then copy the
    /// keyframe's `time`, `qpos`, `qvel`, `act`, `ctrl`, `mocap_pos` and
    /// `mocap_quat`.
    ///
    /// Everything else is what `reset` leaves (warnings, energy, forces,
    /// contacts, plugin state). Call `forward()` afterwards to recompute
    /// derived quantities.
    ///
    /// # MuJoCo equivalence
    ///
    /// `mj_resetDataKeyframe` (MuJoCo 3.5.0 `engine_io.c:1562-1575`), except
    /// that an out-of-range index is refused and `Data` is left unchanged;
    /// MuJoCo resets and skips the copy.
    ///
    /// # Errors
    ///
    /// [`ResetError::InvalidKeyframeIndex`] if `keyframe_idx >= model.nkeyframe`,
    /// else what [`Data::try_reset`] returns.
    pub fn reset_to_keyframe(
        &mut self,
        model: &Model,
        keyframe_idx: usize,
    ) -> Result<(), ResetError> {
        let kf = model
            .keyframes
            .get(keyframe_idx)
            .ok_or(ResetError::InvalidKeyframeIndex {
                index: keyframe_idx,
                nkeyframe: model.nkeyframe,
            })?;
        self.try_reset(model)?;
        self.time = kf.time;
        self.qpos.copy_from(&kf.qpos);
        self.qvel.copy_from(&kf.qvel);
        self.act.copy_from(&kf.act);
        self.ctrl.copy_from(&kf.ctrl);
        self.mocap_pos.copy_from_slice(&kf.mpos);
        self.mocap_quat.copy_from_slice(&kf.mquat);
        Ok(())
    }
}
