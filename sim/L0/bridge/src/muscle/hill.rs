//! Hill-type biomechanical muscle curves and [`mujoco::ActuatorPlugin`].
//!
//! Uses a Gaussian active force-length curve, a Hill hyperbolic force-velocity
//! curve, an exponential passive force-length curve, rigid-tendon pennation
//! kinematics, and Millard asymmetric activation dynamics via
//! [`mujoco::forward_pipeline::muscle_dynamics`].

use mujoco::{ActuatorPlugin, ActuatorView, Real};

use super::{resolve_dynprm, resolve_peak_force};

/// Gaussian active force-length curve (Hill-type muscle).
///
/// Peaks at `1.0` for `norm_len == 1.0` and returns `0.0` outside `[0.5, 1.6]`.
#[must_use]
pub fn hill_active_fl(norm_len: f64) -> f64 {
    let (w_asc, w_desc) = (0.45, 0.56);
    let (l_min, l_max) = (0.5, 1.6);
    if !(l_min..=l_max).contains(&norm_len) {
        return 0.0;
    }
    let w = if norm_len <= 1.0 { w_asc } else { w_desc };
    let x = (norm_len - 1.0) / w;
    (-x * x).exp()
}

/// Hill hyperbolic force-velocity curve.
///
/// Evaluates to `1.0` at isometric (`norm_vel == 0.0`), `0.0` at or below max
/// shortening (`norm_vel <= -1.0`), and approaches `1.5` during eccentric
/// lengthening.
#[must_use]
pub fn hill_force_velocity(norm_vel: f64) -> f64 {
    let a = 0.25;
    let fv_max = 1.5;
    if norm_vel <= -1.0 {
        0.0
    } else if norm_vel <= 0.0 {
        (1.0 + norm_vel) / (1.0 - norm_vel / a)
    } else {
        1.0 + (fv_max - 1.0) * norm_vel / (norm_vel + a)
    }
}

/// Exponential passive force-length curve (Hill-type muscle).
///
/// Evaluates to `0.0` for `norm_len <= 1.0` and rises exponentially for
/// `norm_len > 1.0`.
#[must_use]
pub fn hill_passive_fl(norm_len: f64) -> f64 {
    let shape = 4.0;
    if norm_len <= 1.0 {
        0.0
    } else {
        (shape * (norm_len - 1.0)).exp_m1() / shape.exp_m1()
    }
}

/// Intrinsic parameters for a Hill-type rigid-tendon muscle.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HillMuscleParams {
    /// Peak isometric force (N). If negative, auto-computed as `scale / acc0`.
    pub f0: Real,
    /// Auto-scaling target acceleration force numerator used when `f0 < 0.0`.
    pub scale: Real,
    /// Optimal fiber length `L0` (m).
    pub optimal_fiber_length: Real,
    /// Tendon slack length `Lts` (m).
    pub tendon_slack_length: Real,
    /// Maximum contraction velocity in optimal fiber lengths per second (`vmax`).
    pub max_contraction_velocity: Real,
    /// Pennation angle at optimal fiber length (rad).
    pub pennation_angle: Real,
}

impl Default for HillMuscleParams {
    fn default() -> Self {
        Self {
            f0: -1.0,
            scale: 200.0,
            optimal_fiber_length: 0.1,
            tendon_slack_length: 0.2,
            max_contraction_velocity: 10.0,
            pennation_angle: 0.0,
        }
    }
}

/// Stateful Hill-type muscle [`ActuatorPlugin`].
#[derive(Clone, Debug, PartialEq)]
pub struct HillMusclePlugin {
    /// Intrinsic muscle parameters.
    pub params: HillMuscleParams,
    /// Optional explicit `[tau_act, tau_deact, smoothing_width]` override.
    /// When `None`, reads `model.actuator_dynprm` (falling back to `[0.01, 0.04, 0.0]`).
    pub dynprm: Option<[Real; 3]>,
}

impl HillMusclePlugin {
    /// Construct a Hill muscle plugin with model-default activation time constants.
    #[must_use]
    pub const fn new(params: HillMuscleParams) -> Self {
        Self {
            params,
            dynprm: None,
        }
    }

    /// Construct a Hill muscle plugin with explicit activation dynamics parameters
    /// `[tau_act, tau_deact, smoothing_width]`.
    #[must_use]
    pub const fn with_dynprm(params: HillMuscleParams, dynprm: [Real; 3]) -> Self {
        Self {
            params,
            dynprm: Some(dynprm),
        }
    }

    /// Compute the signed actuator transmission force (tension negative) for a
    /// given MTU length, velocity, activation, and `acc0`.
    #[must_use]
    pub fn eval_force(&self, length: Real, velocity: Real, act: Real, acc0: Real) -> Real {
        let p = self.params;
        let f0 = resolve_peak_force(p.f0, p.scale, acc0);
        let cos_penn = p.pennation_angle.cos().max(1e-10);
        let fiber_length = (length - p.tendon_slack_length) / cos_penn;
        let fiber_velocity = velocity / cos_penn;
        let norm_len = fiber_length / p.optimal_fiber_length.max(1e-10);
        let norm_vel =
            fiber_velocity / (p.optimal_fiber_length * p.max_contraction_velocity).max(1e-10);

        let active = -f0 * hill_active_fl(norm_len) * hill_force_velocity(norm_vel) * cos_penn;
        let passive = -f0 * hill_passive_fl(norm_len) * cos_penn;
        active * act + passive
    }
}

impl ActuatorPlugin for HillMusclePlugin {
    fn act_dim(&self) -> usize {
        1
    }

    fn act_dot(&self, view: ActuatorView<'_>, act_dot_out: &mut [Real]) {
        if let (Some(&act), Some(out)) = (view.act.last(), act_dot_out.last_mut()) {
            let prm = resolve_dynprm(self.dynprm, view.model, view.actuator_id);
            *out = mujoco::forward_pipeline::muscle_dynamics(view.ctrl, act, &prm);
        }
    }

    fn compute_force(&self, view: ActuatorView<'_>) -> Real {
        let act = view.act.last().copied().unwrap_or(view.ctrl);
        let acc0 = view
            .model
            .actuator_acc0
            .get(view.actuator_id)
            .copied()
            .unwrap_or(1.0);
        self.eval_force(view.length, view.velocity, act, acc0)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use crate::muscle::attach_hill_muscle;
    use approx::assert_relative_eq;

    const HILL_XML: &str = r#"
<mujoco model="hill_plugin_test">
  <option timestep="0.002" gravity="0 0 0"/>
  <worldbody>
    <body name="b" pos="0 0 0">
      <joint name="s" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <general name="m" joint="s" dyntype="muscle" dynprm="0.01 0.04 0" ctrllimited="true" ctrlrange="0 1"/>
  </actuator>
</mujoco>
"#;

    #[test]
    fn hill_curves_match_expected_shapes() {
        assert_relative_eq!(hill_active_fl(1.0), 1.0, epsilon = 1e-12);
        assert_eq!(hill_active_fl(0.49), 0.0);
        assert_eq!(hill_active_fl(1.61), 0.0);
        assert!(hill_active_fl(0.7) < hill_active_fl(0.9));

        assert_relative_eq!(hill_force_velocity(0.0), 1.0, epsilon = 1e-12);
        assert_eq!(hill_force_velocity(-1.0), 0.0);
        assert_eq!(hill_force_velocity(-1.5), 0.0);
        assert!(hill_force_velocity(-0.5) > 0.0 && hill_force_velocity(-0.5) < 1.0);
        assert!(hill_force_velocity(0.5) > 1.0);

        assert_eq!(hill_passive_fl(0.9), 0.0);
        assert_eq!(hill_passive_fl(1.0), 0.0);
        assert!(hill_passive_fl(1.5) > hill_passive_fl(1.3));
    }

    #[test]
    fn hill_plugin_runs_in_mujoco_pipeline() {
        let mut model = mujoco::load_model_xml_str(HILL_XML, None).expect("compile");
        let plugin = HillMusclePlugin::new(HillMuscleParams {
            f0: 1000.0,
            scale: 200.0,
            optimal_fiber_length: 0.1,
            tendon_slack_length: 0.2,
            max_contraction_velocity: 10.0,
            pennation_angle: 0.0,
        });
        assert_eq!(plugin.act_dim(), 1);
        let inst = attach_hill_muscle(&mut model, 0, plugin).expect("attach");
        assert!(
            model
                .actuator_plugin(inst)
                .and_then(|p| p.downcast_ref::<HillMusclePlugin>())
                .is_some()
        );

        let mut data = mujoco::make_data(&model);
        // Set slide qpos = lts + l0 = 0.3 so norm_len = 1.0 (isometric optimal).
        data.qpos[0] = 0.3;
        data.act[0] = 0.5;
        data.ctrl[0] = 1.0;
        mujoco::forward(&model, &mut data);

        // Active force = -1000 * 1.0 * 1.0 * 1.0 * 0.5 = -500 N.
        assert_relative_eq!(data.actuator_force[0], -500.0, epsilon = 1e-9);
        assert!(data.act_dot[0] > 0.0);

        // Stepping increases activation and accelerates the body toward -X.
        mujoco::step(&model, &mut data);
        assert!(data.act[0] > 0.5);
        assert!(data.qvel[0] < 0.0);

        // Auto-scaling path (`f0 < 0.0`) + explicit `with_dynprm` override.
        let auto_plugin =
            HillMusclePlugin::with_dynprm(HillMuscleParams::default(), [0.02, 0.05, 0.0]);
        assert_relative_eq!(
            auto_plugin.eval_force(0.3, 0.0, 1.0, 2.0),
            -100.0,
            epsilon = 1e-9
        );
    }
}
