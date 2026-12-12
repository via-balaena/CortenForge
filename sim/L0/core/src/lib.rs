//! Core physics simulation engine.
//!
//! This crate provides the MuJoCo-aligned Model/Data architecture for physics-based
//! simulations, including collision detection (GJK/EPA, BVH, height fields, SDF),
//! contact resolution, and forward/inverse dynamics. It follows
//! Todorov's design where:
//!
//! - [`Model`] holds what stepping reads and does not write; its fields are
//!   public and may be edited between steps, after which
//!   [`Model::recompute_derived`] recomputes the fields derived from them
//! - [`Data`] is dynamic: the state (its doc lists which fields) and what the
//!   forward pass computes from it
//! - Body poses are computed via forward kinematics
//!
//! # Architecture
//!
//! ```text
//! ┌─────────────────────────────────────────────────────────────┐
//! │                         Model                               │
//! │  Kinematic tree, joint definitions, geometries, options     │
//! └─────────────────────────┬───────────────────────────────────┘
//!                           │
//!                           ▼
//! ┌─────────────────────────────────────────────────────────────┐
//! │                          Data                               │
//! │  Dynamic: qpos, qvel → FK → xpos, xquat                     │
//! │  step(): checks → forward() → checks → integrate()          │
//! └─────────────────────────────────────────────────────────────┘
//! ```
//!
//! [`Data::step`] checks its inputs and the state (a NaN or a diverging value
//! in `qpos` or `qvel` resets the data, unless `DISABLE_AUTORESET`), runs the
//! forward pass ([`Data::forward`]), checks the acceleration the same way, and
//! advances with the model's integrator: [`Data::integrate`] (the history, the
//! activations, the sleep step, velocity, position and time, the warm start),
//! or under RK4 its four stages. Calling
//! `forward()` and `integrate()` by hand skips the state and acceleration
//! checks (and `ENABLE_FWDINV`'s comparison), and under RK4 takes an Euler
//! step. A step runs on the calling thread: the `parallel` feature steps the
//! environments of [`BatchSim::step_all`] on several, each its own.
//!
//! # Layer 0 Crate
//!
//! This is a Layer 0 crate with **zero Bevy dependencies**. It can be used in:
//!
//! - Headless training loops
//! - Hardware control code
//! - Analysis tools
//! - Other engines
//!
//! # Quick Start
//!
//! ```ignore
//! use sim_core::{Model, Data};
//! use sim_mjcf::load_model;
//!
//! // Load a model from MJCF
//! let model = load_model(MJCF_XML).expect("Failed to load model");
//!
//! // Create simulation data
//! let mut data = model.make_data();
//!
//! // Step the simulation
//! for _ in 0..1000 {
//!     data.step(&model)?;
//! }
//!
//! // Access body poses (computed from qpos via FK)
//! for i in 0..model.nbody {
//!     println!("Body {} position: {:?}", i, data.xpos[i]);
//! }
//! ```

#![deny(clippy::unwrap_used, clippy::expect_used)]
#![warn(missing_docs)]
#![allow(
    clippy::missing_const_for_fn,       // Many methods can't be const due to nalgebra
    clippy::suboptimal_flops,           // mul_add style changes aren't always clearer
    clippy::neg_cmp_op_on_partial_ord,  // !(x >= 0.0) is intentional for NaN rejection
    clippy::option_if_let_else,         // if-let is often more readable than map_or_else
    clippy::too_many_lines,             // Physics functions naturally have many steps
    clippy::doc_markdown,               // Not all technical terms need backticks
)]

// Core type definitions (enums, Model, Data, contacts, keyframes)
pub mod types;

// Linear algebra utilities (Cholesky, LU, sparse solve)
pub mod linalg;

// Dynamics computations (spatial algebra, CRBA, RNE, factorization)
pub mod dynamics;

// Joint visitor pattern and motion subspace
pub mod joint_visitor;

// Tendon kinematics (fixed-path and spatial-path)
pub mod tendon;

// Sensor pipeline (position, velocity, acceleration, postprocess)
pub mod sensor;

// Energy queries (potential + kinetic)
pub mod energy;

// Constraint system (assembly, dispatch, solver orchestration)
pub mod constraint;

// Forward dynamics pipeline (step, forward, position, velocity, passive, actuation, acceleration)
pub mod forward;
pub use forward::MjStage;

// Jacobian computation and position differentiation/integration
pub mod jacobian;

// Integration dispatch (Euler, implicit tendon K/D, RK4)
pub mod integrate;

// Actuator and sensor history buffers (delays)
pub(crate) mod history;

/// Quaternion arithmetic as MuJoCo's.
pub(crate) mod quat;

// Inverse dynamics (§52)
pub mod inverse;

// Island discovery and sleep/wake state machine (§16)
pub mod island;

// Collision detection pipeline (dispatch, narrow-phase, contact params)
pub mod collision;

// Core simulation algorithms
pub mod convex_hull;
pub mod gjk_epa;
pub mod heightfield;
pub mod mesh;
pub(crate) mod mesh_octree;
pub(crate) mod mesh_polygons;
pub mod mid_phase;
pub mod raycast;
pub mod sdf;

// Simulation transition derivatives (FD and analytical)
pub mod derivatives;

// Contact geometry types (moved from sim-contact)
pub mod contact;

// State reset (§41 S8f) — mj_reset_data free function
pub mod reset;

// Plugin/extension system (§66) — trait, types, registry
pub mod plugin;

// Batched simulation (N independent environments sharing one Model)
pub mod batch;

// Validation framework for physics examples and integration tests
pub mod validation;

// Canonical test-model fixtures (gated). See module docs for the
// `test-fixtures` feature contract.
#[cfg(any(test, feature = "test-fixtures"))]
pub mod test_fixtures;

pub use batch::BatchSim;
pub use cf_geometry::{Aabb, Axis, Bounded, Shape};
pub use convex_hull::{ConvexHull, convex_hull, quickhull};

pub use cf_geometry::closest_point_on_triangle;
pub use contact::{ContactForce, ContactManifold, ContactPoint};
pub use heightfield::{HeightFieldContact, HeightFieldData};
pub use mesh::{
    MeshContact, TriangleMeshData, mesh_capsule_contact, mesh_mesh_contact,
    mesh_mesh_deepest_contact, mesh_sphere_contact, triangle_capsule_contact,
    triangle_sphere_contact,
};
pub use mid_phase::{Bvh, BvhPrimitive, bvh_from_mesh, bvh_from_triangle_mesh, query_bvh_pair};
pub use raycast::{RaycastHit, SceneRayHit, raycast_scene, raycast_shape};
pub use sdf::{
    PhysicsShape, SdfContact, SdfGrid, ShapeConcave, ShapeConvex, ShapeSphere, sdf_box_contact,
    sdf_capsule_contact, sdf_point_contact, sdf_sphere_contact,
};

// Enums, error types, constants, and Model construction (extracted to types/ module)
pub use types::{
    ActuatorDynamics,
    ActuatorError,
    ActuatorTransmission,
    BiasType,
    // One body's applied force and torque (types/body_wrench.rs)
    BodyWrench,
    ConstraintState,
    ConstraintType,
    // Contact representation (extracted to types/contact_types.rs)
    Contact,
    ContactPair,
    // Disable flag constants (§41 S1)
    DISABLE_ACTUATION,
    DISABLE_AUTORESET,
    DISABLE_CLAMPCTRL,
    DISABLE_CONSTRAINT,
    DISABLE_CONTACT,
    DISABLE_DAMPER,
    DISABLE_EQUALITY,
    DISABLE_EULERDAMP,
    DISABLE_FILTERPARENT,
    DISABLE_FRICTIONLOSS,
    DISABLE_GRAVITY,
    DISABLE_ISLAND,
    DISABLE_LIMIT,
    DISABLE_MIDPHASE,
    DISABLE_NATIVECCD,
    DISABLE_REFSAFE,
    DISABLE_SENSOR,
    DISABLE_SPRING,
    DISABLE_WARMSTART,
    // Data struct (extracted to types/data.rs)
    Data,
    // Enable flag constants (§41 S1)
    ENABLE_ENERGY,
    ENABLE_FWDINV,
    ENABLE_INVDISCRETE,
    ENABLE_MULTICCD,
    ENABLE_OVERRIDE,
    ENABLE_SLEEP,
    // Name↔index lookup (§59)
    ElementType,
    EqualityType,
    ExcludeError,
    FlexBendingType,
    FlexSelfCollide,
    GainType,
    GeomType,
    HistoryError,
    Integrator,
    InterpolationType,
    JacobianType,
    JointLayoutError,
    // Keyframe (extracted to types/keyframe.rs)
    Keyframe,
    // An actuator's length range (types/length_range.rs)
    LengthRangeError,
    LengthRangeMode,
    LengthRangeOpt,
    // The history buffers' bound (types/enums.rs)
    MAX_HISTORY,
    // Numeric validation (§41 S8a)
    MAX_VAL,
    MIN_AWAKE,
    MIN_VAL,
    MakeDataError,
    MjJointType,
    MjObjectType,
    MjSensorDataType,
    MjSensorType,
    Model,
    ModelError,
    // Warning system (§41 S8b)
    NUM_WARNINGS,
    RangeError,
    ReferenceError,
    ResetError,
    SameFrame,
    // Model struct (extracted to types/model.rs)
    // Sensor callback stage
    SensorStage,
    SleepPolicy,
    SleepState,
    SolverStat,
    SolverType,
    StepError,
    TendonError,
    TendonType,
    Warning,
    WarningStat,
    WrapType,
    // Flag helpers (§41 S1)
    actuator_disabled,
    // Model construction helpers (extracted to types/model_init.rs)
    compute_dof_lengths,
    disabled,
    enabled,
    is_bad,
    mj_warning,
};

pub use reset::mj_reset_data;

// The mass matrix's factor and solve (MuJoCo's mj_factorM and mj_solveM)
pub use dynamics::factor::{mj_factor_m, mj_mul_m, mj_solve_m};
pub use energy::mj_energy_vel;

// Spatial algebra types (extracted to dynamics/spatial.rs)
pub use dynamics::SpatialVector;

// Re-export nalgebra types that appear in public API (Data, Model fields).
// Downstream crates should not need a direct nalgebra dependency just to use
// xpos, xquat, qpos, etc.
pub use nalgebra::{DMatrix, DVector, Matrix3, Matrix6, UnitQuaternion, Vector3};

// MuJoCo-style physics pipeline types (primary API — not yet extracted)
// Pyramidal force recovery (§32) — extracted to constraint/solver
pub use constraint::solver::decode_pyramid;

// A contact's Jacobian rows in its frame (MuJoCo's mj_contactJacobian)
pub use constraint::jacobian::compute_contact_jacobian;

pub use jacobian::{
    // Utility functions for position/velocity differentiation
    mj_apply_ft,
    mj_differentiate_pos,
    mj_integrate_pos_explicit,
    // Jacobian infrastructure (§40a derivative tests)
    mj_jac,
    mj_jac_body,
    mj_jac_point,
    mj_jac_site,
};

pub use derivatives::{
    DampingJacobian, DerivativeConfig, FrictionJacobian, InertiaJacobian,
    InverseDynamicsDerivatives, MassJacobian, TrajectoryDampingJacobian, TrajectoryInertiaJacobian,
    TrajectoryMassJacobian, TransitionMatrices, fd_convergence_check, mass_directional_derivative,
    max_relative_error, mjd_damping_jacobian, mjd_damping_trajectory_jacobian,
    mjd_friction_jacobian, mjd_inertia_jacobian, mjd_inertia_trajectory_jacobian, mjd_inverse_fd,
    mjd_mass_jacobian, mjd_mass_trajectory_jacobian, mjd_passive_vel, mjd_quat_integrate,
    mjd_smooth_pos, mjd_smooth_vel, mjd_sub_quat, mjd_transition, mjd_transition_fd,
    mjd_transition_hybrid, validate_analytical_vs_fd,
};

// Re-export key types from sim-types for convenience
pub use sim_types::{BodyId, Pose};

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::similar_names,
    clippy::unreadable_literal,
    clippy::uninlined_format_args,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::manual_range_contains,
    clippy::map_unwrap_or
)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_model_data_basic() {
        // Test basic Model/Data API using n-link pendulum
        let model = Model::n_link_pendulum(1, 1.0, 0.1);
        let mut data = model.make_data();

        // Initial position should be zero (equilibrium)
        assert_relative_eq!(data.qpos[0], 0.0, epsilon = 1e-6);

        // Start at 45 degrees (not equilibrium) so it will swing
        data.qpos[0] = std::f64::consts::FRAC_PI_4;
        data.forward(&model).expect("forward failed");

        // Step for 0.5 seconds
        for _ in 0..500 {
            data.step(&model).expect("step failed");
        }

        // Pendulum should have swung past equilibrium (negative angle now)
        // Since we started at +45°, it should have swung down and past 0
        assert!(data.qpos[0].abs() > 1e-3, "Pendulum should swing");
    }

    #[test]
    fn test_model_data_energy() {
        // Test energy conservation in zero gravity using n-link pendulum
        // Create a pendulum but step without gravity (check kinetic energy conservation)
        let mut model = Model::n_link_pendulum(1, 1.0, 0.1);
        model.gravity = nalgebra::Vector3::zeros();
        model.enableflags |= ENABLE_ENERGY; // Explicitly enable energy tracking
        let mut data = model.make_data();

        // Give it initial velocity
        data.qvel[0] = 1.0;
        data.forward(&model).expect("forward failed");

        let initial_ke = data.energy_kinetic;

        // Step for a while
        for _ in 0..1000 {
            data.step(&model).expect("step failed");
        }

        let final_ke = data.energy_kinetic;

        // Energy should be conserved (within 1%)
        let drift = (final_ke - initial_ke).abs() / initial_ke;
        assert!(drift < 0.01, "Energy drift too large: {}%", drift * 100.0);
    }
}
