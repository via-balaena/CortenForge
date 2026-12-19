//! Actuator definition types.
//!
//! An [`ActuatorDef`] drives either a [`super::TendonDef`] or a [`super::JointDef`]
//! directly (via [`ActuatorTarget`]) with an actuation model defined by
//! [`ActuatorKind`]. These map to MJCF `<actuator>` elements in both
//! [`super::Mechanism::to_model`] and [`super::Mechanism::to_mjcf`].
//!
//! Downstream mapping to `mujoco`:
//! - `Motor` → `<general>` (direct force/torque motor)
//! - `Muscle` → `<muscle>` (Hill-type muscle model)
//! - `Velocity` → `<velocity>` (velocity servo: `force = kv * (ctrl - v)`)

/// Target driven by an [`ActuatorDef`].
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ActuatorTarget {
    /// Drives a named [`super::TendonDef`].
    Tendon(String),
    /// Drives a named [`super::JointDef`] directly (e.g., wheel axle or motorized hinge).
    Joint(String),
}

impl ActuatorTarget {
    /// Name of the targeted tendon or joint.
    #[must_use]
    pub fn name(&self) -> &str {
        match self {
            Self::Tendon(name) | Self::Joint(name) => name,
        }
    }
}

/// Kind of actuator driving a tendon or joint.
///
/// Uses robotics/biomechanics names that map to `MuJoCo` actuator types for
/// simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ActuatorKind {
    /// Direct force/torque motor (`<general>`).
    Motor,
    /// Hill-type muscle model (force-length-velocity curves, `<muscle>`).
    Muscle,
    /// Velocity servo (`force = kv * (ctrl - v)`, `<velocity>`).
    ///
    /// `ctrl` is the target velocity in the target's own units (`rad/s` for
    /// revolute joints, `mm/s` for prismatic joints and tendons), and actuator
    /// force is clamped to `force_range`.
    Velocity,
}

/// Actuator driving a tendon or joint in a mechanism.
///
/// Use [`ActuatorDef::new`] for tendon-driven actuators, [`ActuatorDef::on_joint`]
/// for direct joint drives, or [`ActuatorDef::joint_velocity`] for a joint speed
/// controller.
///
/// # Example
///
/// ```
/// use cf_design::{ActuatorDef, ActuatorKind};
///
/// let motor = ActuatorDef::new("wrist_motor", "flexor_1", ActuatorKind::Motor, (-50.0, 50.0))
///     .with_ctrl_range(-1.0, 1.0);
/// assert_eq!(motor.tendon(), Some("flexor_1"));
///
/// let wheel_drive = ActuatorDef::joint_velocity("wheel_drive", "axle", 20.0, (-100.0, 100.0))
///     .with_ctrl_range(-15.0, 15.0);
/// assert_eq!(wheel_drive.joint(), Some("axle"));
/// assert_eq!(wheel_drive.velocity_gain(), Some(20.0));
/// ```
#[derive(Debug, Clone)]
pub struct ActuatorDef {
    name: String,
    target: ActuatorTarget,
    kind: ActuatorKind,
    force_range: (f64, f64),
    ctrl_range: Option<(f64, f64)>,
    velocity_gain: Option<f64>,
}

impl ActuatorDef {
    /// Create an actuator driving a named [`super::TendonDef`].
    ///
    /// - `tendon` — name of the [`super::TendonDef`] this actuator drives.
    /// - `force_range` — `(min, max)` force/torque the actuator can exert.
    ///
    /// For [`ActuatorKind::Velocity`], `kv` defaults to `1.0` and can be
    /// customized with [`with_velocity_gain`](Self::with_velocity_gain).
    ///
    /// # Panics
    ///
    /// Panics if any name is empty, or `force_range` has non-finite bounds
    /// or `min >= max`.
    #[must_use]
    pub fn new(
        name: impl Into<String>,
        tendon: impl Into<String>,
        kind: ActuatorKind,
        force_range: (f64, f64),
    ) -> Self {
        let tendon = tendon.into();
        assert!(!tendon.is_empty(), "actuator tendon must not be empty");
        Self::with_target(
            name.into(),
            ActuatorTarget::Tendon(tendon),
            kind,
            force_range,
        )
    }

    /// Create an actuator driving a named [`super::JointDef`] directly.
    ///
    /// - `joint` — name of the [`super::JointDef`] this actuator drives (must not
    ///   be [`super::JointKind::Fixed`], checked by [`super::MechanismBuilder::validate`]).
    /// - `force_range` — `(min, max)` torque/force the actuator can exert (in
    ///   model units: `kg·mm²/s²` for revolute, `kg·mm/s²` for prismatic).
    ///
    /// Intended primarily for 1-DOF joints ([`super::JointKind::Revolute`] and
    /// [`super::JointKind::Prismatic`]): because a scalar gear `[g, 0, 0, 0, 0, 0]`
    /// is emitted, targeting [`super::JointKind::Ball`] drives only local-X
    /// rotation, targeting [`super::JointKind::Free`] drives only world-X
    /// translation, and [`ActuatorKind::Muscle`] cannot calibrate length ranges
    /// on a free joint.
    ///
    /// For [`ActuatorKind::Velocity`], `kv` defaults to `1.0` and can be
    /// customized with [`with_velocity_gain`](Self::with_velocity_gain).
    ///
    /// # Panics
    ///
    /// Panics if any name is empty, or `force_range` has non-finite bounds
    /// or `min >= max`.
    #[must_use]
    pub fn on_joint(
        name: impl Into<String>,
        joint: impl Into<String>,
        kind: ActuatorKind,
        force_range: (f64, f64),
    ) -> Self {
        let joint = joint.into();
        assert!(!joint.is_empty(), "actuator joint must not be empty");
        Self::with_target(name.into(), ActuatorTarget::Joint(joint), kind, force_range)
    }

    /// Create a velocity-servo actuator driving a [`super::JointDef`] directly.
    ///
    /// Implements MuJoCo's `<velocity>` force law `force = kv * (ctrl - qvel)`
    /// clamped to `force_range`, where `ctrl` is the desired joint velocity
    /// (`rad/s` for revolute, `mm/s` for prismatic). Gear stays at `1.0` even
    /// when [`with_ctrl_range`](Self::with_ctrl_range) is set so `ctrl` remains
    /// directly in velocity units. Intended for 1-DOF joints (on multi-DOF
    /// [`super::JointKind::Ball`] or [`super::JointKind::Free`] joints, scalar
    /// gear `[1, 0, ...]` acts only on the first DOF component).
    ///
    /// # Panics
    ///
    /// Panics if any name is empty, `kv` is not positive and finite, or
    /// `force_range` has non-finite bounds or `min >= max`.
    #[must_use]
    pub fn joint_velocity(
        name: impl Into<String>,
        joint: impl Into<String>,
        kv: f64,
        force_range: (f64, f64),
    ) -> Self {
        Self::on_joint(name, joint, ActuatorKind::Velocity, force_range).with_velocity_gain(kv)
    }

    fn with_target(
        name: String,
        target: ActuatorTarget,
        kind: ActuatorKind,
        force_range: (f64, f64),
    ) -> Self {
        assert!(!name.is_empty(), "actuator name must not be empty");
        assert!(
            force_range.0.is_finite() && force_range.1.is_finite(),
            "actuator force_range bounds must be finite"
        );
        assert!(
            force_range.0 < force_range.1,
            "actuator force_range min must be less than max, got [{}, {}]",
            force_range.0,
            force_range.1
        );

        let velocity_gain = matches!(kind, ActuatorKind::Velocity).then_some(1.0);
        Self {
            name,
            target,
            kind,
            force_range,
            ctrl_range: None,
            velocity_gain,
        }
    }

    /// Set the velocity feedback gain `kv` on an [`ActuatorKind::Velocity`] actuator.
    ///
    /// # Panics
    ///
    /// Panics if this actuator's kind is not [`ActuatorKind::Velocity`], or if
    /// `kv` is not positive and finite.
    #[must_use]
    pub fn with_velocity_gain(mut self, kv: f64) -> Self {
        assert_eq!(
            self.kind,
            ActuatorKind::Velocity,
            "with_velocity_gain is only valid for ActuatorKind::Velocity"
        );
        assert!(
            kv > 0.0 && kv.is_finite(),
            "actuator velocity gain kv must be positive and finite, got {kv}"
        );
        self.velocity_gain = Some(kv);
        self
    }

    /// Set the control input range for simulation.
    ///
    /// For [`ActuatorKind::Motor`] and [`ActuatorKind::Muscle`], gear is scaled
    /// so `ctrl_range` spans `force_range`. For [`ActuatorKind::Velocity`],
    /// `ctrl_range` directly bounds the commanded target velocity (`rad/s` or
    /// `mm/s`) with `gear = 1.0`.
    ///
    /// # Panics
    ///
    /// Panics if `min >= max` or either bound is non-finite.
    #[must_use]
    pub fn with_ctrl_range(mut self, min: f64, max: f64) -> Self {
        assert!(
            min.is_finite() && max.is_finite(),
            "actuator ctrl_range bounds must be finite"
        );
        assert!(
            min < max,
            "actuator ctrl_range min must be less than max, got [{min}, {max}]"
        );
        self.ctrl_range = Some((min, max));
        self
    }

    /// Actuator name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Target driven by this actuator (tendon or joint).
    #[must_use]
    pub const fn target(&self) -> &ActuatorTarget {
        &self.target
    }

    /// Name of the tendon this actuator drives, if it targets a tendon.
    #[must_use]
    pub fn tendon(&self) -> Option<&str> {
        match &self.target {
            ActuatorTarget::Tendon(name) => Some(name),
            ActuatorTarget::Joint(_) => None,
        }
    }

    /// Name of the joint this actuator drives, if it targets a joint.
    #[must_use]
    pub fn joint(&self) -> Option<&str> {
        match &self.target {
            ActuatorTarget::Joint(name) => Some(name),
            ActuatorTarget::Tendon(_) => None,
        }
    }

    /// Actuator kind (motor, muscle, or velocity servo).
    #[must_use]
    pub const fn kind(&self) -> ActuatorKind {
        self.kind
    }

    /// Velocity feedback gain `kv`, if this is an [`ActuatorKind::Velocity`] actuator.
    #[must_use]
    pub const fn velocity_gain(&self) -> Option<f64> {
        self.velocity_gain
    }

    /// Force/torque range `(min, max)`.
    #[must_use]
    pub const fn force_range(&self) -> (f64, f64) {
        self.force_range
    }

    /// Control input range, if set.
    #[must_use]
    pub const fn ctrl_range(&self) -> Option<(f64, f64)> {
        self.ctrl_range
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_actuator() -> ActuatorDef {
        ActuatorDef::new("motor_1", "flexor_1", ActuatorKind::Motor, (-50.0, 50.0))
    }

    // ── ActuatorKind ─────────────────────────────────────────────────

    #[test]
    fn actuator_kind_variants() {
        let kinds = [
            ActuatorKind::Motor,
            ActuatorKind::Muscle,
            ActuatorKind::Velocity,
        ];
        for (i, a) in kinds.iter().enumerate() {
            for (j, b) in kinds.iter().enumerate() {
                assert_eq!(i == j, a == b);
            }
        }
    }

    #[test]
    fn actuator_kind_is_copy() {
        let k = ActuatorKind::Motor;
        let k2 = k; // Copy
        assert_eq!(k, k2);
    }

    // ── ActuatorDef construction ─────────────────────────────────────

    #[test]
    fn actuator_new_valid() {
        let a = make_actuator();
        assert_eq!(a.name(), "motor_1");
        assert_eq!(a.target(), &ActuatorTarget::Tendon("flexor_1".to_owned()));
        assert_eq!(a.target().name(), "flexor_1");
        assert_eq!(a.tendon(), Some("flexor_1"));
        assert_eq!(a.joint(), None);
        assert_eq!(a.kind(), ActuatorKind::Motor);
        assert_eq!(a.velocity_gain(), None);
        assert_eq!(a.force_range(), (-50.0, 50.0));
        assert!(a.ctrl_range().is_none());
    }

    #[test]
    fn actuator_muscle_variant() {
        let a = ActuatorDef::new("bicep", "flexor", ActuatorKind::Muscle, (0.0, 200.0));
        assert_eq!(a.kind(), ActuatorKind::Muscle);
        assert_eq!(a.velocity_gain(), None);
    }

    #[test]
    fn actuator_on_joint_and_velocity() {
        let m = ActuatorDef::on_joint("hinge_motor", "elbow", ActuatorKind::Motor, (-20.0, 20.0));
        assert_eq!(m.target(), &ActuatorTarget::Joint("elbow".to_owned()));
        assert_eq!(m.target().name(), "elbow");
        assert_eq!(m.joint(), Some("elbow"));
        assert_eq!(m.tendon(), None);
        assert_eq!(m.velocity_gain(), None);

        let v_default = ActuatorDef::on_joint("v0", "axle", ActuatorKind::Velocity, (-50.0, 50.0));
        assert_eq!(v_default.kind(), ActuatorKind::Velocity);
        assert_eq!(v_default.velocity_gain(), Some(1.0));

        let v = ActuatorDef::joint_velocity("drive", "axle", 25.0, (-100.0, 100.0))
            .with_ctrl_range(-10.0, 10.0);
        assert_eq!(v.name(), "drive");
        assert_eq!(v.joint(), Some("axle"));
        assert_eq!(v.tendon(), None);
        assert_eq!(v.kind(), ActuatorKind::Velocity);
        assert_eq!(v.velocity_gain(), Some(25.0));
        assert_eq!(v.ctrl_range(), Some((-10.0, 10.0)));
    }

    #[test]
    #[should_panic(expected = "actuator name must not be empty")]
    fn actuator_rejects_empty_name() {
        let _a = ActuatorDef::new("", "tendon", ActuatorKind::Motor, (-1.0, 1.0));
    }

    #[test]
    #[should_panic(expected = "actuator tendon must not be empty")]
    fn actuator_rejects_empty_tendon() {
        let _a = ActuatorDef::new("act", "", ActuatorKind::Motor, (-1.0, 1.0));
    }

    #[test]
    #[should_panic(expected = "actuator joint must not be empty")]
    fn actuator_rejects_empty_joint() {
        let _a = ActuatorDef::on_joint("act", "", ActuatorKind::Motor, (-1.0, 1.0));
    }

    #[test]
    #[should_panic(expected = "velocity gain kv must be positive and finite")]
    fn actuator_rejects_non_positive_velocity_gain() {
        let _a = ActuatorDef::joint_velocity("drive", "axle", 0.0, (-10.0, 10.0));
    }

    #[test]
    #[should_panic(expected = "velocity gain kv must be positive and finite")]
    fn actuator_rejects_nan_velocity_gain() {
        let _a = ActuatorDef::joint_velocity("drive", "axle", f64::NAN, (-10.0, 10.0));
    }

    #[test]
    #[should_panic(expected = "with_velocity_gain is only valid for ActuatorKind::Velocity")]
    fn actuator_rejects_velocity_gain_on_motor() {
        let _a = make_actuator().with_velocity_gain(5.0);
    }

    #[test]
    #[should_panic(expected = "force_range min must be less than max")]
    fn actuator_rejects_invalid_force_range() {
        let _a = ActuatorDef::new("act", "t", ActuatorKind::Motor, (10.0, -10.0));
    }

    #[test]
    #[should_panic(expected = "force_range min must be less than max")]
    fn actuator_rejects_equal_force_range() {
        let _a = ActuatorDef::new("act", "t", ActuatorKind::Motor, (5.0, 5.0));
    }

    #[test]
    #[should_panic(expected = "force_range bounds must be finite")]
    fn actuator_rejects_nan_force_range() {
        let _a = ActuatorDef::new("act", "t", ActuatorKind::Motor, (f64::NAN, 1.0));
    }

    // ── ctrl_range builder ───────────────────────────────────────────

    #[test]
    fn actuator_with_ctrl_range() {
        let a = make_actuator().with_ctrl_range(-1.0, 1.0);
        assert_eq!(a.ctrl_range(), Some((-1.0, 1.0)));
    }

    #[test]
    #[should_panic(expected = "ctrl_range min must be less than max")]
    fn actuator_rejects_invalid_ctrl_range() {
        let _a = make_actuator().with_ctrl_range(1.0, -1.0);
    }

    #[test]
    #[should_panic(expected = "ctrl_range bounds must be finite")]
    fn actuator_rejects_nan_ctrl_range() {
        let _a = make_actuator().with_ctrl_range(f64::NAN, 1.0);
    }
}
