//! Layer-0 adapter bridging `mujoco` (`cortenforge-mj`) with CortenForge's
//! `nalgebra` views, CSG SDF plugins, biomechanical muscle plugins, parameter
//! Jacobians, validation trackers, and canonical test fixtures.
//!
//! # Layer 0
//!
//! Pure Rust, `#![forbid(unsafe_code)]`, zero Bevy or GPU dependencies, and
//! `wasm32-unknown-unknown` compatible.

#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
#![warn(missing_docs)]

pub use mujoco;

/// Compile an MJCF XML string with no virtual filesystem (`mujoco::load_model_xml_str(xml, None)`).
///
/// # Errors
/// Returns [`mujoco::SpecError`] if the XML is malformed or fails compilation.
pub fn load_xml(xml: &str) -> Result<mujoco::MjModel, mujoco::SpecError> {
    mujoco::load_model_xml_str(xml, None)
}

pub mod batch;
#[cfg(any(test, feature = "test-fixtures"))]
pub mod fixtures;
pub mod muscle;
pub mod param_fd;
pub mod sdf;
pub mod validation;
pub mod views;

pub use batch::{
    BatchSim, PerEnvError, PerEnvStack, StepError, check_data_shape, data_diverged,
    forward_checked, is_bad, refresh_kinematics_and_sensors, step_checked,
};
pub use muscle::{
    HillMuscleParams, HillMusclePlugin, MillardCurves, MillardMuscleParams, MillardMusclePlugin,
    SmoothSegmentedFunction, attach_hill_muscle, attach_millard_muscle, default_millard_curves,
    hill_active_fl, hill_force_velocity, hill_passive_fl, millard_active_gain,
    millard_isometric_path_force, millard_passive_bias, millard_path_force,
};
pub use param_fd::{
    DampingTrajectoryJacobian, DerivativeConfig, FrictionTrajectoryJacobian,
    InertiaTrajectoryJacobian, MassTrajectoryJacobian, ParamJacobianError, TransitionJacobians,
    damping_jacobian, damping_trajectory_jacobian, friction_jacobian, friction_waypoint_jacobian,
    inertia_jacobian, inertia_trajectory_jacobian, mass_jacobian, mass_trajectory_jacobian,
    param_waypoint_jacobian, state_tangent, transition_jacobians,
};
pub use sdf::{
    CsgSdfPlugin, OctreeStats, PhysicsShape, SdfContact, SdfGrid, ShapeConcave, ShapeConvex,
    ShapeSphere, attach_physics_shape, compute_shape_contact, compute_shape_plane_contact,
    geom_physics_shape, octree_contact_detect, octree_contact_detect_with_stats, sdf_plane_contact,
    sdf_sdf_contact,
};
pub use validation::{
    Check, EnergyConservationTracker, EnergyMonotonicityTracker, EnergyTracker, EquilibriumTracker,
    LimitTracker, MomentumTracker, PeriodTracker, QuaternionNormTracker, all_passed,
    debug_text_without_nan, max_abs_or_nan, max_or_nan, min_or_nan, print_report,
    quat_rotation_angle,
};
pub use views::{
    actuator_id, actuator_name, body_id, body_name, body_pose, body_xipos, body_xpos, body_xquat,
    ctrl_vec, dense_mass_matrix, dim, geom_id, geom_name, geom_pose, geom_xmat, geom_xpos,
    geom_xquat, id2name, joint_id, joint_name, mat3_from_mj, mocap_pos, mocap_quat, name2id,
    qacc_vec, qfrc_applied_vec, qfrc_passive_vec, qpos_vec, qpos_vec_mut, quat_from_mat3,
    quat_from_mj, quat_to_mj, qvel_vec, qvel_vec_mut, sensor_id, sensor_name, sensor_slice,
    sensordata_vec, set_mocap_pose, site_id, site_name, site_pose, site_xmat, site_xpos, tendon_id,
    total_energy, total_mass, xmat_mat3,
};

#[cfg(test)]
#[allow(clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn load_xml_compiles_valid_and_rejects_invalid() {
        let ok = load_xml("<mujoco><worldbody/></mujoco>").expect("valid xml");
        assert_eq!(ok.nbody, 1);
        assert!(load_xml("<mujoco><bad").is_err());
    }
}
