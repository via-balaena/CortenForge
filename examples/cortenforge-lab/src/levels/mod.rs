//! Level implementations and unified NaN-safe challenge evaluation.

pub mod contact;
pub mod mechanisms;
pub mod pipeline;
pub mod rigid;
pub mod soft;

use std::collections::BTreeMap;

use cf_geometry::IndexedMesh;
use mesh_types::AttributedMesh;
use mujoco::{MjData, MjModel};
use nalgebra::Point3;
use sim_bevy::model_data::MuscleAttachment;
use sim_soft::{Vec3 as SoftVec3, VertexId};

use crate::catalog::LevelId;

/// Named parameter values for the currently active level.
#[derive(Debug, Default, Clone)]
pub struct ParamMap {
    values: BTreeMap<&'static str, f64>,
}

impl ParamMap {
    /// Populate default parameter values from a level's catalog metadata.
    #[must_use]
    pub fn defaults_for(level: LevelId) -> Self {
        let mut values = BTreeMap::new();
        for tuner in level.meta().tuners {
            values.insert(tuner.key, tuner.default_value);
        }
        Self { values }
    }

    /// Populate suggested challenge-solution values from a level's catalog metadata.
    #[must_use]
    pub fn solution_for(level: LevelId) -> Self {
        let mut values = BTreeMap::new();
        for tuner in level.meta().tuners {
            values.insert(tuner.key, tuner.solution_value);
        }
        Self { values }
    }

    /// Read a parameter value, falling back to `fallback` if absent or non-finite.
    #[must_use]
    pub fn get(&self, key: &str, fallback: f64) -> f64 {
        self.values
            .get(key)
            .copied()
            .filter(|v| v.is_finite())
            .unwrap_or(fallback)
    }

    /// Update a finite parameter value.
    pub fn set(&mut self, key: &'static str, value: f64) {
        if value.is_finite() {
            self.values.insert(key, value);
        }
    }
}

/// One key-value row displayed in the right-hand telemetry table.
#[derive(Debug, Clone)]
pub struct TelemetryRow {
    /// Short metric label.
    pub label: String,
    /// Formatted value with units.
    pub value: String,
}

impl TelemetryRow {
    /// Convenience constructor.
    #[must_use]
    pub fn new(label: impl Into<String>, value: impl Into<String>) -> Self {
        Self {
            label: label.into(),
            value: value.into(),
        }
    }
}

/// Result of evaluating a level's playable challenge objective.
///
/// Any non-finite value entering evaluation MUST map to [`Self::Failed`] so
/// `NaN` or `±inf` can never masquerade as progress or completion.
#[derive(Debug, Clone, PartialEq)]
pub enum ChallengeStatus {
    /// Objective is actively being pursued (`fraction` in `0.0..=1.0`).
    InProgress {
        /// Human-readable status detail.
        detail: String,
        /// Progress fraction clamped to `0.0..=1.0`.
        fraction: f32,
    },
    /// Objective satisfied cleanly with finite state.
    Passed {
        /// Summary of the achieved measurement.
        detail: String,
    },
    /// Objective failed (for example, non-finite physics state or error).
    Failed {
        /// Explanation of the failure.
        reason: String,
    },
}

impl ChallengeStatus {
    /// Returns `true` only when the challenge has cleanly passed.
    #[must_use]
    pub const fn is_passed(&self) -> bool {
        matches!(self, Self::Passed { .. })
    }

    /// Construct an [`Self::InProgress`] status with safe finite clamping.
    #[must_use]
    pub fn progress(detail: impl Into<String>, fraction: f64) -> Self {
        if !fraction.is_finite() {
            return Self::Failed {
                reason: "Non-finite progress metric detected".to_owned(),
            };
        }
        #[allow(clippy::cast_possible_truncation)]
        let clamped = fraction.clamp(0.0, 1.0) as f32;
        Self::InProgress {
            detail: detail.into(),
            fraction: clamped,
        }
    }
}

/// Helper verifying that every scalar in `vals` is finite.
#[must_use]
pub fn all_finite(vals: &[f64]) -> bool {
    vals.iter().all(|v| v.is_finite())
}

/// Special visual overlay options for rigid-body MuJoCo levels.
#[derive(Default)]
pub struct RigidVisualExtras {
    /// Geom names that should carry motion trails (`(geom_name, [r, g, b])`).
    pub trails: Vec<(&'static str, [f32; 3])>,
    /// Muscle attachment geometry for Hill muscle levels.
    pub muscles: Vec<MuscleAttachment>,
    /// Optional spatial tendon name to render with cylinder-wrap gizmos.
    pub wrap_tendon: Option<(&'static str, &'static str)>,
    /// Optional static attributed design meshes spawned alongside the physics scene.
    pub static_design_meshes: Vec<(AttributedMesh, Point3<f64>, [f32; 3])>,
}

/// Live MuJoCo rigid/articulated/SDF level instance.
pub struct RigidLevel {
    /// Compiled MuJoCo model.
    pub model: MjModel,
    /// Mutable simulation state stepped in real time.
    pub data: MjData,
    /// Per-level persistent metrics (initial energy, bounce apex, hold timer, etc.).
    pub tracker: RigidTracker,
    /// Optional trails, muscle cylinders, tendon gizmos, or side-by-side design parts.
    pub extras: RigidVisualExtras,
}

/// Per-level stateful accumulator for rigid-body challenges (strictly NaN-safe).
#[derive(Debug, Default, Clone)]
pub struct RigidTracker {
    /// Reference initial total mechanical energy (`1.1`, `1.2`).
    pub initial_energy: f64,
    /// Peak relative energy drift observed so far (`1.1`), poisoned to `NaN` on non-finite.
    pub max_energy_drift_pct: f64,
    /// Peak tip-to-tip separation (`1.2`), poisoned to `NaN` on non-finite.
    pub max_separation: f64,
    /// Instantaneous constraint/limit torque (`1.3`), poisoned to `NaN` on non-finite.
    pub current_limit_torque: f64,
    /// Peak constraint/limit torque (`1.3`), poisoned to `NaN` on non-finite.
    pub peak_limit_torque: f64,
    /// Peak limit penetration in degrees (`1.3`), poisoned to `NaN` on non-finite.
    pub max_penetration_deg: f64,
    /// Whether the bounce sphere hit the ground (`2.2`).
    pub bounce_hit_ground: bool,
    /// Maximum post-bounce apex (`2.2`), poisoned to `NaN` on non-finite.
    pub bounce_apex: f64,
    /// Accumulated steady-hold seconds (`1.3`, `3.2`).
    pub hold_seconds: f64,
    /// Peak tendon wrap count observed (`3.1`).
    pub max_wrap_points: usize,
    /// Peak flexion angle observed in degrees (`3.3`, `5.2`).
    pub peak_flex_deg: f64,
    /// Whether cocontraction threshold was reached (`3.3`).
    pub cocontracted: bool,
    /// Whether any non-finite value was ever encountered during stepping.
    pub saw_non_finite: bool,
}

/// Visual rigid plate specification for Chapter 4 soft-body scenes (in physics Z-up coords).
#[derive(Debug, Clone)]
pub struct SoftPlates {
    /// Horizontal center `(x, y)` in physics coordinates (maps to Bevy `(x, z)`).
    pub center_xy: [f64; 2],
    /// Stationary bottom plate height `z` in physics coordinates.
    pub bottom_z: f64,
    /// Optional per-frame top plate heights `z` synchronized with `frames`.
    pub top_z_frames: Option<Vec<f64>>,
    /// Half-extent along each horizontal axis in physics coordinates.
    pub half_extent: f64,
}

/// Captured soft-body or coupled-impact trajectory level instance (Chapter 4).
#[derive(Debug, Clone)]
pub struct SoftReplayLevel {
    /// Rest vertex positions of the tetrahedral mesh (in physics Z-up coordinates).
    pub rest_positions: Vec<SoftVec3>,
    /// Outward-wound boundary triangle indices for `sim-bevy-soft`.
    pub boundary_faces: Vec<[VertexId; 3]>,
    /// Captured frames of flat `3 * n_vertices` positions (in physics Z-up coordinates).
    pub frames: Vec<Vec<f64>>,
    /// Playback frame interval in seconds (scaled for slow-motion readability).
    pub frame_dt: f64,
    /// Visual scale factor lifting cm-scale soft meshes to Bevy meter scale.
    pub render_scale: f32,
    /// Optional coupled rigid striker frames: `(pivot_xyz, fist_xyz, fist_radius)` in physics space.
    pub striker_frames: Option<Vec<([f64; 3], [f64; 3], f64)>>,
    /// Optional visual rigid bottom/top plate geometry in physics space.
    pub plates: Option<SoftPlates>,
    /// Pre-evaluated telemetry rows from the completed FEM solve.
    pub telemetry: Vec<TelemetryRow>,
    /// Pre-evaluated challenge status from the completed FEM solve.
    pub status: ChallengeStatus,
}

/// Static or stage-driven procedural CAD/mesh level instance (Chapter 5).
#[derive(Debug, Clone)]
pub struct DesignLevel {
    /// Meshes to display: `(mesh, offset_physics_coords, color_rgb, translucent)`.
    pub meshes: Vec<(IndexedMesh, Point3<f64>, [f32; 3], bool)>,
    /// Optional force vectors `(origin_physics, magnitude)` drawn as gizmo arrows.
    pub force_arrows: Vec<(Point3<f64>, f32)>,
    /// Telemetry rows measured from the procedural geometry/mesh pipeline.
    pub telemetry: Vec<TelemetryRow>,
    /// Challenge status evaluated on the generated geometry/printability report.
    pub status: ChallengeStatus,
}

/// Active runtime payload for any of the 15 levels.
pub enum LevelRuntime {
    /// Live real-time MuJoCo physics simulation.
    Rigid(Box<RigidLevel>),
    /// Pre-solved soft-body FEM or coupled rigid–soft replay.
    SoftReplay(Box<SoftReplayLevel>),
    /// Procedural CAD / mesh / lattice / printability visualization.
    Design(Box<DesignLevel>),
}

/// Build the initial [`LevelRuntime`] for `level` using `params`.
///
/// # Errors
/// Returns an error message if model compilation or FEM meshing fails.
pub fn build_level(level: LevelId, params: &ParamMap) -> Result<LevelRuntime, String> {
    match level {
        LevelId::PendulumEnergy => rigid::build_pendulum_energy(params).map(box_rigid),
        LevelId::DoublePendulumChaos => rigid::build_double_pendulum(params).map(box_rigid),
        LevelId::JointLimitsStop => rigid::build_joint_limits(params).map(box_rigid),
        LevelId::FrictionSlope => contact::build_friction_slope(params).map(box_rigid),
        LevelId::BounceImpedance => contact::build_bounce_impedance(params).map(box_rigid),
        LevelId::SdfBallInBowl => contact::build_sdf_ball_in_bowl(params).map(box_rigid),
        LevelId::SpatialTendonWrap => mechanisms::build_spatial_tendon_wrap(params).map(box_rigid),
        LevelId::PdServoTracking => mechanisms::build_pd_servo(params).map(box_rigid),
        LevelId::AntagonistMuscles => mechanisms::build_antagonist_muscles(params).map(box_rigid),
        LevelId::SoftSphereDrop => soft::build_soft_sphere_drop(params).map(box_soft),
        LevelId::CompressiveBlock => soft::build_compressive_block(params).map(box_soft),
        LevelId::CoupledImpact => soft::build_coupled_impact(params).map(box_soft),
        LevelId::BioSolidSculptor => pipeline::build_bio_solid_sculptor(params).map(box_design),
        LevelId::TendonFinger => pipeline::build_tendon_finger(params).map(box_rigid),
        LevelId::FullPipeline => pipeline::build_full_pipeline(params).map(box_design),
    }
}

fn box_rigid(lvl: RigidLevel) -> LevelRuntime {
    LevelRuntime::Rigid(Box::new(lvl))
}

fn box_soft(lvl: SoftReplayLevel) -> LevelRuntime {
    LevelRuntime::SoftReplay(Box::new(lvl))
}

fn box_design(lvl: DesignLevel) -> LevelRuntime {
    LevelRuntime::Design(Box::new(lvl))
}

/// Apply live per-step controls and update stateful trackers for a [`RigidLevel`].
pub fn step_rigid_level(level: LevelId, rigid: &mut RigidLevel, params: &ParamMap) {
    // Apply live control inputs before stepping.
    match level {
        LevelId::JointLimitsStop => rigid::apply_joint_limits_ctrl(rigid, params),
        LevelId::SpatialTendonWrap => mechanisms::apply_tendon_wrap_ctrl(rigid, params),
        LevelId::PdServoTracking => mechanisms::apply_pd_servo_ctrl(rigid, params),
        LevelId::AntagonistMuscles => mechanisms::apply_muscle_ctrl(rigid, params),
        LevelId::TendonFinger => pipeline::apply_finger_ctrl(rigid, params),
        _ => {}
    }

    if sim_bridge::step_checked(&rigid.model, &mut rigid.data).is_err()
        || rigid.data.qpos.iter().any(|v| !v.is_finite())
        || rigid.data.qvel.iter().any(|v| !v.is_finite())
    {
        rigid.tracker.saw_non_finite = true;
        return;
    }

    // Update level-specific metrics.
    match level {
        LevelId::PendulumEnergy => rigid::sample_pendulum_energy(rigid),
        LevelId::DoublePendulumChaos => rigid::sample_double_pendulum(rigid),
        LevelId::JointLimitsStop => rigid::sample_joint_limits(rigid, params),
        LevelId::BounceImpedance => contact::sample_bounce_impedance(rigid),
        LevelId::SpatialTendonWrap => mechanisms::sample_tendon_wrap(rigid),
        LevelId::PdServoTracking => mechanisms::sample_pd_servo(rigid, params),
        LevelId::AntagonistMuscles => mechanisms::sample_antagonist_muscles(rigid),
        LevelId::TendonFinger => pipeline::sample_tendon_finger(rigid),
        _ => {}
    }
}

/// Evaluate live telemetry and challenge status for a [`RigidLevel`] without wrapping in [`LevelRuntime`].
#[must_use]
pub fn evaluate_rigid_level(
    level: LevelId,
    rigid: &RigidLevel,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    if rigid.tracker.saw_non_finite {
        return (
            vec![TelemetryRow::new("State", "NON-FINITE")],
            ChallengeStatus::Failed {
                reason: "Simulation produced non-finite state".to_owned(),
            },
        );
    }
    match level {
        LevelId::PendulumEnergy => rigid::eval_pendulum_energy(rigid, params),
        LevelId::DoublePendulumChaos => rigid::eval_double_pendulum(rigid, params),
        LevelId::JointLimitsStop => rigid::eval_joint_limits(rigid, params),
        LevelId::FrictionSlope => contact::eval_friction_slope(rigid, params),
        LevelId::BounceImpedance => contact::eval_bounce_impedance(rigid),
        LevelId::SdfBallInBowl => contact::eval_sdf_ball_in_bowl(rigid),
        LevelId::SpatialTendonWrap => mechanisms::eval_tendon_wrap(rigid),
        LevelId::PdServoTracking => mechanisms::eval_pd_servo(rigid, params),
        LevelId::AntagonistMuscles => mechanisms::eval_antagonist_muscles(rigid),
        LevelId::TendonFinger => pipeline::eval_tendon_finger(rigid),
        _ => (Vec::new(), ChallengeStatus::progress("Running", 0.0)),
    }
}

/// Evaluate live telemetry and challenge status for any [`LevelRuntime`].
#[must_use]
pub fn evaluate_level(
    level: LevelId,
    runtime: &LevelRuntime,
    params: &ParamMap,
) -> (Vec<TelemetryRow>, ChallengeStatus) {
    match runtime {
        LevelRuntime::Rigid(r) => evaluate_rigid_level(level, r, params),
        LevelRuntime::SoftReplay(s) => (s.telemetry.clone(), s.status.clone()),
        LevelRuntime::Design(d) => (d.telemetry.clone(), d.status.clone()),
    }
}
