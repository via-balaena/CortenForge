//! Integration tests for the sim-* crate ecosystem.
//!
//! These tests verify end-to-end functionality of the simulation pipeline:
//! - MJCF loading → Model/Data simulation (MuJoCo-aligned API)
//! - URDF loading → Model/Data simulation (via MJCF conversion)
//! - Musculoskeletal dynamics (muscles, tendons)
//! - Sensor readings from simulation state
//! - Phase 7 validation tests for MuJoCo consolidation
//! - Phase 6 collision detection validation

// ============================================================================
// Phase 6: Collision Detection Tests
// ============================================================================

/// Shared test utilities: tolerances, rotations, assertion helpers.
#[macro_use]
pub mod collision_test_utils;

/// Plane collision tests: all primitives vs infinite plane.
pub mod collision_plane;

/// Primitive-primitive collision tests: analytical pairs.
pub mod collision_primitives;

/// Edge case tests: numerical pathology, degenerate geometry.
pub mod collision_edge_cases;

/// Performance tests: regression gates, scaling validation.
pub mod collision_performance;

/// Collision against MuJoCo 3.5.0: contacts and resting bodies.
pub mod collision_parity;

// ============================================================================
// Equality Constraint Tests (connect, weld, joint coupling)
// ============================================================================

/// Equality constraint tests: connect, weld, joint coupling.
pub mod equality_constraints;

/// Constraint impedance against MuJoCo 3.5.0: one impedance from the norm of
/// a connect's or a weld's violation, a row's from `pos - margin`, solref's
/// format checks, the impedance's exact tests, the cones' R and μ, every
/// row's diagApprox from its R, and a weld's torquescale.
pub mod impedance_parity;

// ============================================================================
// Implicit Integration Tests (spring-damper stability)
// ============================================================================

/// Implicit spring-damper integration tests: stability, accuracy, convergence.
pub mod implicit_integration;

/// The implicit integrators against MuJoCo 3.5.0: `M − h·∂f/∂v` on MuJoCo's
/// patterns and its factors, and the simple bodies and copied frames.
pub mod implicit_parity;

// ============================================================================
// RK4 Integration Tests (True 4-stage Runge-Kutta)
// ============================================================================

/// RK4 integration tests: order-of-convergence, energy conservation, quaternion
/// correctness, contact handling, sensor non-corruption, warmstart preservation.
pub mod rk4_integration;

/// Quaternion integration against MuJoCo 3.5.0, bit for bit.
pub mod quat_integration;

/// Joint transmissions on ball and free joints against MuJoCo 3.5.0.
pub mod joint_transmission;

/// Each actuator's velocity against MuJoCo 3.5.0's sparse dot of its moment
/// row with `qvel`, at the dense and the sparse Jacobian.
pub mod actuator_velocity_parity;

/// Runs against MuJoCo 3.5.0's on models sim-mjcf compiles as MuJoCo does.
pub mod trajectory_parity;

/// The smooth force's sum against MuJoCo 3.5.0's order.
pub mod smooth_force_parity;

/// The velocity derivative `qDeriv` against MuJoCo 3.5.0's order of terms.
pub mod velocity_derivative_parity;

/// A site's rangefinder against MuJoCo 3.5.0's `mj_ray`.
pub mod rangefinder_parity;

/// A loaded signed distance field geom against MuJoCo 3.5.0's: its octree's
/// reads, its contacts, its rays.
pub mod sdf_parity;

/// Each mesh's bounding-volume hierarchy against MuJoCo 3.5.0's.
pub mod mesh_bvh_parity;

/// A user gain's, bias's and dynamics' actuator against MuJoCo 3.5.0's with
/// its callbacks set and unset.
pub mod user_actuator_parity;

/// MuJoCo 3.5.0's actuation passes: callbacks across actuators, a PID
/// plugin's actuator, the clamp and the mapping over every actuator.
pub mod actuator_pass_parity;

/// Ellipsoid and inertia-box fluid forces and velocity derivatives against
/// MuJoCo 3.5.0 through 300 steps.
pub mod fluid_ellipsoid_parity;

// ============================================================================
// Default Class Resolution Tests
// ============================================================================

/// Default class resolution in the builder.
pub mod default_classes;

// ============================================================================
// Spatial Tendon Tests (Acceptance tests for §4 Spatial Tendons + Wrapping)
// ============================================================================

/// Spatial tendon tests: pulley divisor, wrapping, Jacobian correctness.
pub mod spatial_tendons;

// ============================================================================
// Tendon Springlength Tests (§22 Tendon springlength + Deadband Physics)
// ============================================================================

/// Tendon springlength: parsing, defaults, sentinel, deadband physics.
pub mod tendon_springlength;

// ============================================================================
// Exact Mesh Inertia Tests (§23 exactmeshinertia + Full Tensor Pipeline)
// ============================================================================

/// Exact mesh inertia: parsing, algorithm, pipeline refactor, multi-geom.
pub mod exactmeshinertia;

// ============================================================================
// §43 Mesh Inertia Modes Tests (Phase 9, Spec B)
// ============================================================================

/// Mesh inertia modes: shell, legacy, convex, primitive shell formulas,
/// shellinertia rejection, default inheritance, ellipsoid volume fix.
pub mod mesh_inertia_modes;

// ============================================================================
// Site-Transmission Actuator Tests (§5 Site-Transmission Actuators)
// ============================================================================

/// Site-transmission tests: Mode A/B, common-ancestor, sensors, validation.
pub mod site_transmission;

// ============================================================================
// Activation Clamping Tests (§34 actlimited/actrange/actearly)
// ============================================================================

/// Activation clamping tests: actlimited, actrange, actearly, muscle defaults.
pub mod activation_clamping;

// ============================================================================
// Gravity Compensation Tests (§35 gravcomp)
// ============================================================================

/// Gravcomp tests: full/partial/over/negative compensation, kinematic chain,
/// sleep filtering, CoM offset, Jacobian projection, qfrc_gravcomp isolation.
pub mod gravcomp;

// ============================================================================
// Actuator and Sensor Delays (history buffers)
// ============================================================================

/// Delays against MuJoCo 3.5.0's history buffers: delayed actuators and
/// sensors, buffer initialisation, interval sensors, refusals.
pub mod history;

// ============================================================================
// Body-Transmission Actuator Tests (§36 adhesion)
// ============================================================================

/// Adhesion tests: moment computation, contact normal Jacobian, force sign,
/// gear bypass, multiple contacts, kinematic chain, two-body contacts.
pub mod adhesion;

// ============================================================================
// Tendon Equality Constraint Tests (§37)
// ============================================================================

/// Tendon equality tests: two-tendon coupling, single-tendon lock, polynomial
/// coupling, solver compatibility, solref/solimp sensitivity, inactive bypass.
pub mod tendon_equality;

// ============================================================================
// Existing Test Modules
// ============================================================================

pub mod batch_sim;
pub mod cg_solver;
pub mod mjcf_sensors;
pub mod model_data_pipeline;
pub mod passive_forces;
pub mod thermostat_joint_layout;
pub mod validation;

// ============================================================================
// Analytical Derivatives Tests (§12, Part 1: Steps 0–7)
// ============================================================================

/// Derivative infrastructure tests: FD, analytical qDeriv, acceptance criteria 1–23.
pub mod derivatives;

/// The hybrid transition derivative against pure finite differences, swept
/// over actuator kinds, transmissions, states, controls and integrators.
pub mod hybrid_fd_sweep;

/// Bodies carrying two or more joints against MuJoCo 3.5.0: the velocity
/// products, the body accumulators, four integrators and the derivatives.
pub mod multi_joint_bias;

// ============================================================================
// Keyframe & Mocap Body Tests (§14)
// ============================================================================

/// Keyframe parsing, reset, mocap body semantics, validation error tests.
pub mod keyframes;

// ============================================================================
// Newton Solver Tests (§15 Phase A + B)
// ============================================================================

/// Newton solver integration tests: convergence, warmstart, the iteration cap.
pub mod newton_solver;

// ============================================================================
// Sleeping / Body Deactivation Tests (§16)
// ============================================================================

/// Sleep deactivation tests: tree enumeration, policies, wake detection,
/// pipeline skip, sensor freezing, batch independence.
pub mod sleeping;

/// Sleep against MuJoCo 3.5.0: kinematic trees, automatic sleep policies,
/// body sleep states, sleeping tendons and actuators, and a woken tree's.
pub mod sleep_parity;

/// Sleep under RK4: a sleeping tree stays asleep (registry `D-RK4-SLEEP`).
pub mod rk4_sleep;

/// RK4 against MuJoCo 3.5.0: the activations of the stages.
pub mod rk4_parity;

/// Muscles against MuJoCo 3.5.0: the force resolved at each call, the bias
/// from `biasprm`, the clamps.
pub mod muscle_parity;

/// Activations against MuJoCo 3.5.0: a disabled actuator's `act_dot`, the
/// filter's time constant.
pub mod activation_parity;

/// The mass matrix's factor and solve against MuJoCo 3.5.0: on its own
/// pattern, Euler's damped factor, a sleeping tree's rows.
pub mod mass_factor_parity;

/// Constraints without rows against MuJoCo 3.5.0: an all-zero Jacobian adds
/// none.
pub mod empty_rows_parity;

/// An explicit pair of two geoms on one simple body: MuJoCo 3.5.0 stops at
/// the sparse size and runs at the dense one (registry `D-SAME-BODY-PAIR`).
pub mod same_body_pair;

/// Each row's velocity `J·qvel`, reference acceleration and `efc_b` against
/// MuJoCo 3.5.0, bit for bit.
pub mod reference_rows_parity;

/// Each row's dof chain at the sparse size against MuJoCo 3.5.0: every rigid
/// row kind's chain and values.
pub mod sparse_rows_parity;

/// A flex's edge rows from a flex equality, as MuJoCo's: one per non-rigid
/// edge, R from `flexedge_invweight0` and the diagonal approximation from R.
pub mod flex_equality_rows;

/// The vertex bodies of a `<flex body=...>` built at run time.
pub mod flex_test_utils;

/// A flex's radius, element layers, element–vertex pairs and hierarchy, and
/// its element and node boxes each step, against MuJoCo 3.5.0's.
pub mod flex_data_parity;

/// Newton and CG against MuJoCo 3.5.0's primal solver: bit for bit given its
/// inputs, and through the pipeline.
pub mod primal_solver_parity;

/// The rows' inverse inertia `efc_AR`, PGS and noslip against MuJoCo 3.5.0's
/// dual solvers, bit for bit given its inputs.
pub mod dual_solver_parity;

/// The Jacobians against MuJoCo 3.5.0: `mj_jac` from MuJoCo's `cdof`,
/// `mj_applyFT`, gravity compensation, a contact's rows, connect and weld
/// rows, the spatial tendons' Jacobians, and the kinetic energy.
pub mod jacobian_parity;

/// The body spatial quantities against MuJoCo 3.5.0, about each tree's
/// subtree centre of mass: the dofs' motion axes, the body and composite
/// inertias, the mass matrix (with `dof_M0`) and the bias force, the body
/// velocities and the axes' rates, the object and subtree velocities read
/// from them, the body accelerations and forces with the accelerometer, and
/// the bias force's derivative in the velocities.
pub mod com_frame_parity;

// ============================================================================
// Flex Solver Unification Tests (§6b)
// ============================================================================

/// The flex collision goldens of MuJoCo 3.5.0, each case compared with
/// sim-core's run.
pub mod flex_golden;
pub mod flex_rigid_parity;
/// A flex against a flex and against itself, against MuJoCo 3.5.0, from
/// its golden.
pub mod flex_self_parity;
/// Flex unification acceptance tests: AC1–AC15 from future_work_6b_precursor_to_7.
pub mod flex_unified;

// ============================================================================
// Unified PGS/CG Solver Tests (§29)
// ============================================================================

/// Unified PGS/CG solver tests: ne/nf bookkeeping, all constraint types, cost guard, primal CG.
pub mod unified_solvers;

/// Phase 13 Spec B — PGS early termination, solver_stat, Newton regression.
pub mod pgs_spec_b;

/// Regression: elliptic contact friction rows' regularization, the normal
/// row's at impratio 1 and equal sliding frictions.
pub mod elliptic_friction_regularization;

// ============================================================================
// Noslip Post-Processor Tests (§33)
// ============================================================================

/// Noslip acceptance tests: PGS/CG/Newton noslip, friction-loss, pyramidal.
pub mod noslip;

// ============================================================================
// Ball Joint Limits Tests (§38)
// ============================================================================

/// Ball joint limit tests: cone constraint, Jacobian, wrapping, multi-joint,
/// near-π, degenerate range, negative-w, unnormalized quaternion, margin anchor.
pub mod ball_joint_limits;

// ============================================================================
// Fluid / Aerodynamic Force Tests (§40)
// ============================================================================

/// Fluid force tests: inertia-box model, ellipsoid model, body dispatch,
/// default inheritance, kappa quadrature, mass guard, zero fluid regression.
#[allow(clippy::excessive_precision, clippy::needless_range_loop)]
pub mod fluid_forces;

// ============================================================================
// Fluid Force Velocity Derivative Tests (§40a)
// ============================================================================

/// Fluid derivative tests: ∂qfrc_fluid/∂qvel for both models, FD validation,
/// energy dissipation, symmetry, guards, joint types, multi-body.
#[allow(clippy::excessive_precision, clippy::needless_range_loop)]
pub mod fluid_derivatives;

// ============================================================================
// DT-35: Tendon Implicit Spring/Damper Tests
// ============================================================================

/// Tendon implicit spring/damper tests: non-diagonal K/D coupling, deadband,
/// energy dissipation, Newton solver, spatial tendons, multi-tendon summation.
pub mod tendon_implicit;

// ============================================================================
// §41 Runtime Flag Conformance Tests
// ============================================================================

/// Runtime flag conformance tests: AC1–AC48 behavioral gating verification.
pub mod runtime_flags;

// ============================================================================
// §41 AC18 Golden-File Flag Conformance Tests
// ============================================================================

/// Golden-file conformance tests: MuJoCo-reference .npy comparison for flag behavior.
pub mod golden_flags;

/// Phase 13 Session 0 diagnostic: per-constraint-row comparison against MuJoCo.
pub mod phase13_diagnostic;

// ============================================================================
// §53 Split-Step API Tests
// ============================================================================

/// Split-step tests: step1/step2 equivalence, force injection.
pub mod split_step;

// ============================================================================
// Pre-step checks
// ============================================================================

/// Timestep and `Data` shape refused at every `Result` entry point.
pub mod step_inputs;

// ============================================================================
// §59 Name Lookup API Tests
// ============================================================================

/// Name lookup tests: name2id/id2name round-trip, nonexistent, out-of-bounds.
pub mod name_lookup;

// ============================================================================
// §51 Body Force Accumulator Tests
// ============================================================================

/// Body force accumulator tests: cacc, cfrc_int, cfrc_ext.
pub mod body_accumulators;

/// Body accumulators and the sensors that read them against MuJoCo 3.5.0's
/// `mj_rnePostConstraint`.
pub mod accumulator_parity;

/// Forward kinematics against MuJoCo 3.5.0's `mj_kinematics`: `qpos − qpos0`,
/// the off-centre ball, `xanchor`/`xaxis`, and its arithmetic.
pub mod kinematics_parity;

/// Tendons against MuJoCo 3.5.0: the spring length at `qpos_spring`, the
/// wraps over spheres and cylinders, the velocities, a fixed tendon naming a
/// joint twice, and the force of a tendon motor.
pub mod tendon_parity;

/// The touch sensor against MuJoCo 3.5.0: each contact's normal force,
/// decoded from its rows, then added.
pub mod touch_parity;

/// Transition derivatives on quaternion joints against MuJoCo 3.5.0: the
/// finite differences' tangent convention and `mjd_quatIntegrate`.
pub mod quaternion_transition;

// ============================================================================
// §52 Inverse Dynamics Tests
// ============================================================================

/// Inverse dynamics tests: round-trip, gravity-only, free body.
pub mod inverse_dynamics;

/// Inverse dynamics against MuJoCo 3.5.0: the constraint force from `qacc`,
/// `mjd_inverseFD`, and the fwdinv comparison.
pub mod inverse_parity;

/// Runtime flags against MuJoCo 3.5.0, each on a scene the flag changes.
pub mod flag_parity;

// ============================================================================
// DT-79 User Callback Tests
// ============================================================================

/// User callback tests: passive, control, contact filter, clone safety.
pub mod callbacks;

// ============================================================================
// DT-21 xfrc_applied Projection Tests
// ============================================================================

/// xfrc_applied tests: free body, hinge torque, anti-gravity, pure torque.
pub mod xfrc_applied;

// ============================================================================
// Phase 4 Audit Tests (CVEL fixes, §56 subtree, lazy gates, acc sensors)
// ============================================================================

/// Phase 4 branch audit: AC-level coverage for CVEL fixes, §56 subtree fields,
/// flg_rnepost lazy gate, and 4A.6 acc-stage sensor refactor.
pub mod sensors_phase4;

// ============================================================================
// DT-103: Spatial Transport Helper Tests
// ============================================================================

/// Spatial transport tests: object_velocity, object_acceleration, object_force,
/// backward compatibility, world body edge cases.
pub mod spatial_transport;

// ============================================================================
// Phase 5: Actuator Completeness Tests (acc0, dampratio, lengthrange)
// ============================================================================

/// Phase 5 Spec A tests: acc0 for all actuator types, dampratio MJCF round-trip,
/// the length range as MuJoCo's run finds it.
pub mod actuator_phase5;

// ============================================================================
// Phase 6: Sensor Completeness Tests (Spec A)
// ============================================================================

/// Phase 6 Spec A tests: objtype attribute parsing (DT-62), multi-geom touch
/// sensor aggregation (DT-64), geom-attached FrameLinAcc/FrameAngAcc (DT-102).
pub mod sensor_phase6;

// ============================================================================
// Phase 6: Sensor Completeness Tests (Spec C)
// ============================================================================

/// Phase 6 Spec C tests: Clock, JointActuatorFrc, GeomDist, GeomNormal, GeomFromTo.
pub mod sensor_phase6_spec_c;

// ============================================================================
// Phase 6: Sensor Completeness Tests (Spec D)
// ============================================================================

/// Phase 6 Spec D tests: sensor history attributes (nsample, interp, delay, interval).
pub mod sensor_phase6_spec_d;

// ============================================================================
// Phase 7: MJCF Parsing & Defaults Gaps — Spec A (DT-2, DT-13, DT-14)
// ============================================================================

/// Phase 7 Spec A tests: equality defaults cascade (DT-2), qpos_spring array
/// (DT-13), actuator type-specific defaults (DT-14).
pub mod phase7_spec_a;

// ============================================================================
// Phase 8: DT-28 Fixed Tendon Multi-DOF Joint Tests
// ============================================================================

/// DT-28 tests: ball/free joints in fixed tendons — qpos/dof index validation,
/// length computation, Jacobian correctness, mixed joint types.
pub mod fixed_tendon_multi_dof;

// ============================================================================
// Phase 8: DT-39 Body-Weight Diagonal Approximation Tests
// ============================================================================

/// DT-39 tests: invweight0 computation, bodyweight diagApprox mode, comparison
/// with exact M⁻¹ diagonal.
pub mod diagapprox_bodyweight;

// ============================================================================
// Phase 8: Spec B — QCQP Cone Projection Tests (DT-19)
// ============================================================================

/// Phase 8 Spec B tests: PGS two-phase ray+QCQP, noslip QCQP rewrite,
/// convergence fixes, CG/Newton regression, cone constraint satisfaction.
pub mod phase8_spec_b_qcqp;

// ============================================================================
// Phase 8: DT-25 Deformable Friction Verification Tests
// ============================================================================

/// DT-25 verification: deformable-rigid friction condim=3 correctness,
/// R-scaling with asymmetric Jacobians, constraint force verification.
pub mod deformable_friction_dt25;

// ============================================================================
// Phase 10: Spec D — Flex-Flex Cross-Object Collision Tests (§42A-v)
// ============================================================================

/// Flex-flex collision tests: bitmask filtering, contact parameter combination,
/// margin/gap additivity, flex_rigid non-gating, multi-flex all-pairs,
/// sentinel-safe downstream pipeline, self/flex-rigid regression.
pub mod flex_flex_collision;

// ============================================================================
// Phase 12: Conformance Model Smoke Tests (temporary — validates D1 models)
// ============================================================================

/// Smoke test: verify all 8 conformance models parse and forward().
pub mod smoke_conformance_models;

// ============================================================================
// Phase 13: Spec C — Composite Body Generation Tests (§46)
// ============================================================================

/// Composite body generation tests: cable chain, naming, excludes, sites,
/// deprecated types, uservert, validation, pipeline ordering.
pub mod composite;

// ============================================================================
// Contact Debug Diagnostic (temporary)
// ============================================================================

/// Diagnostic: multi-body contact solver behavior.
pub mod contact_debug_diagnostic;

// ============================================================================
// DT-179: Mesh Collision Performance Profiling
// ============================================================================

/// DT-179 profiling: mesh-plane collision timing breakdown.
pub mod mesh_collision_profile;

// ============================================================================
// DT-180: Mesh Contact Force Magnitude Diagnostic
// ============================================================================

/// DT-180 diagnostic: mesh vs primitive sphere mass/inertia/contact force comparison.
pub mod mesh_contact_force_diagnostic;

/// Mesh-cylinder and mesh-ellipsoid integration tests (through `mjc_convex`).
pub mod mesh_cylinder_ellipsoid;

// ============================================================================
// Named Accessors (Model::joint_id, Data::joint_qpos, etc.)
// ============================================================================

pub mod named_accessors;

// ============================================================================
// Raycast Heightfield Pipeline Tests
// ============================================================================

/// Height fields through `raycast_scene`: MuJoCo's rays, and data set in code.
pub mod raycast_heightfield;
