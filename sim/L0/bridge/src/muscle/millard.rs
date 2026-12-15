//! Faithful port of OpenSim's `Millard2012EquilibriumMuscle` force-length /
//! force-velocity curves (the default-parameter curves used by `gait2392`) and
//! corresponding [`mujoco::ActuatorPlugin`].
//!
//! Each curve is a C2 quintic-Bézier spline — a port of OpenSim's
//! `SmoothSegmentedFunction` + `SegmentedQuinticBezierToolkit` (`OpenSim/Common`)
//! built by `SmoothSegmentedFunctionFactory` from the documented default
//! parameters.
//!
//! # Attribution
//!
//! Ported from OpenSim 4.6 (`https://github.com/opensim-org/opensim-core`,
//! `OpenSim/Common/SmoothSegmentedFunction.cpp`,
//! `OpenSim/Common/SegmentedQuinticBezierToolkit.cpp`,
//! `OpenSim/Actuators/Millard2012EquilibriumMuscle.cpp`), licensed under the
//! Apache License, Version 2.0.
//!
//! Original OpenSim file copyright & authorship notices:
//! - Copyright (c) 2012 Stanford University and the Authors
//! - Author(s): Matthew Millard, Thomas Uchida, Ajay Seth
//!
//! # References
//!
//! - Millard, Uchida, Seth, Delp (2013), "Flexing computational muscle",
//!   *Journal of Biomechanical Engineering*.

use mujoco::{ActuatorPlugin, ActuatorView, Real};

use super::{resolve_dynprm, resolve_peak_force};

/// OpenSim's curviness rescaling: a user curviness in `[0, 1]` maps to the
/// internal corner-fraction `c = 0.1 + 0.8 * curviness`.
fn scale_curviness(curviness: f64) -> f64 {
    0.1 + 0.8 * curviness
}

/// Evaluate a quintic Bézier (Bernstein form) over the 6 control values `p` at
/// parameter `u in [0, 1]`. `order == 0` gives value, `order >= 1` gives `d/du`.
fn bezier_u(u: f64, p: &[f64; 6], order: u32) -> f64 {
    let v = 1.0 - u;
    match order {
        0 => {
            p[0] * v * v * v * v * v
                + 5.0 * p[1] * u * v * v * v * v
                + 10.0 * p[2] * u * u * v * v * v
                + 10.0 * p[3] * u * u * u * v * v
                + 5.0 * p[4] * u * u * u * u * v
                + p[5] * u * u * u * u * u
        }
        _ => {
            5.0 * ((p[1] - p[0]) * v * v * v * v
                + 4.0 * (p[2] - p[1]) * u * v * v * v
                + 6.0 * (p[3] - p[2]) * u * u * v * v
                + 4.0 * (p[4] - p[3]) * u * u * u * v
                + (p[5] - p[4]) * u * u * u * u)
        }
    }
}

/// Invert `x = bezier_x(u)` for `u in [0, 1]` on one monotone segment via
/// Newton's method (`SegmentedQuinticBezierToolkit::calcU`).
fn calc_u(ax: f64, px: &[f64; 6]) -> f64 {
    const UTOL: f64 = f64::EPSILON * 1e2;
    const MAXITER: u32 = 20;
    let span = px[5] - px[0];
    let mut u = if span.abs() > 1e-15 {
        ((ax - px[0]) / span).clamp(0.0, 1.0)
    } else {
        0.5
    };
    let mut f = bezier_u(u, px, 0) - ax;
    for _ in 0..MAXITER {
        if f.abs() <= UTOL {
            break;
        }
        let df = bezier_u(u, px, 1);
        if df.abs() < 1e-15 {
            break;
        }
        u = (u - f / df).clamp(0.0, 1.0);
        f = bezier_u(u, px, 0) - ax;
    }
    debug_assert!(
        f.abs() < 1e-9,
        "calc_u did not converge: residual {f:e} for x={ax}"
    );
    u
}

/// Build the 6 control points of one corner-shaped quintic Bézier segment
/// (`SegmentedQuinticBezierToolkit::calcQuinticBezierCornerControlPoints`).
// Short knot/slope/control-point names mirror OpenSim's quintic Bézier formulation.
#[allow(clippy::similar_names, clippy::many_single_char_names)]
fn corner(
    x0: f64,
    y0: f64,
    dydx0: f64,
    x1: f64,
    y1: f64,
    dydx1: f64,
    c: f64,
) -> ([f64; 6], [f64; 6]) {
    let root_eps = f64::EPSILON.sqrt();
    let xc = if (dydx0 - dydx1).abs() > root_eps {
        (y1 - y0 - x1 * dydx1 + x0 * dydx0) / (dydx0 - dydx1)
    } else {
        f64::midpoint(x1, x0)
    };
    let yc = (xc - x1) * dydx1 + y1;
    debug_assert!(
        {
            let a = (xc - x0).powi(2) + (yc - y0).powi(2);
            let b = (xc - x1).powi(2) + (yc - y1).powi(2);
            let cc = (x1 - x0).powi(2) + (y1 - y0).powi(2);
            cc > a && cc > b
        },
        "corner control points require a C-shaped (not S-shaped) corner"
    );
    let x0_mid = x0 + c * (xc - x0);
    let y0_mid = y0 + c * (yc - y0);
    let x1_mid = x1 + c * (xc - x1);
    let y1_mid = y1 + c * (yc - y1);
    (
        [x0, x0_mid, x0_mid, x1_mid, x1_mid, x1],
        [y0, y0_mid, y0_mid, y1_mid, y1_mid, y1],
    )
}

/// A C2 quintic-Bézier spline curve (port of OpenSim `SmoothSegmentedFunction`).
#[derive(Clone, Debug)]
pub struct SmoothSegmentedFunction {
    seg_x: Vec<[f64; 6]>,
    seg_y: Vec<[f64; 6]>,
    x_lo: f64,
    x_hi: f64,
    y_lo: f64,
    y_hi: f64,
    dydx_lo: f64,
    dydx_hi: f64,
}

impl SmoothSegmentedFunction {
    /// Evaluate the curve at `x`. Propagates `NaN` rather than silently clamping.
    #[must_use]
    pub fn value(&self, x: f64) -> f64 {
        if x.is_nan() {
            return f64::NAN;
        }
        if x < self.x_lo {
            return self.y_lo + self.dydx_lo * (x - self.x_lo);
        }
        if x > self.x_hi {
            return self.y_hi + self.dydx_hi * (x - self.x_hi);
        }
        let mut idx = self.seg_x.len() - 1;
        for (i, sx) in self.seg_x.iter().enumerate() {
            if x >= sx[0] && x < sx[5] {
                idx = i;
                break;
            }
        }
        let u = calc_u(x, &self.seg_x[idx]);
        bezier_u(u, &self.seg_y[idx], 0)
    }
}

/// The three default Millard2012 fiber curves, built once and reused.
#[derive(Clone, Debug)]
pub struct MillardCurves {
    active_fl: SmoothSegmentedFunction,
    passive_fl: SmoothSegmentedFunction,
    force_velocity: SmoothSegmentedFunction,
}

impl Default for MillardCurves {
    fn default() -> Self {
        Self {
            active_fl: active_force_length_curve(),
            passive_fl: passive_force_length_curve(),
            force_velocity: force_velocity_curve(),
        }
    }
}

/// The default Millard2012 curves, built once and shared process-wide.
#[must_use]
pub fn default_millard_curves() -> &'static MillardCurves {
    static CURVES: std::sync::OnceLock<MillardCurves> = std::sync::OnceLock::new();
    CURVES.get_or_init(MillardCurves::default)
}

impl MillardCurves {
    /// Active force-length multiplier at normalized fiber length `norm_len`.
    #[must_use]
    pub fn active_fl(&self, norm_len: f64) -> f64 {
        self.active_fl.value(norm_len)
    }

    /// Passive (parallel-elastic) force multiplier at normalized fiber length.
    #[must_use]
    pub fn passive_fl(&self, norm_len: f64) -> f64 {
        self.passive_fl.value(norm_len)
    }

    /// Force-velocity multiplier at normalized fiber velocity `norm_vel`.
    #[must_use]
    pub fn force_velocity(&self, norm_vel: f64) -> f64 {
        self.force_velocity.value(norm_vel)
    }
}

// Knot and slope variable names mirror OpenSim's createFiberActiveForceLengthCurve.
#[allow(clippy::similar_names, clippy::many_single_char_names)]
fn active_force_length_curve() -> SmoothSegmentedFunction {
    let (x0, x1, x2, x3) = (0.4441, 0.73, 1.0, 1.8123);
    let ylow = 0.0;
    let dydx = 0.8616;
    let c = scale_curviness(1.0);

    let xdelta = 0.05 * x2;
    let xs = x2 - xdelta;

    let y0 = 0.0;
    let dydx0 = 0.0;
    let y1 = 1.0 - dydx * (xs - x1);
    let dydx01 = 1.25 * (y1 - y0) / (x1 - x0);
    let x01 = x0 + 0.5 * (x1 - x0);
    let y01 = y0 + 0.5 * (y1 - y0);
    let x1s = x1 + 0.5 * (xs - x1);
    let y1s = y1 + 0.5 * (1.0 - y1);
    let dydx1s = dydx;
    let y2 = 1.0;
    let dydx2 = 0.0;
    let y3 = 0.0;
    let dydx3 = 0.0;
    let x23 = (x2 + xdelta) + 0.5 * (x3 - (x2 + xdelta));
    let y23 = y2 + 0.5 * (y3 - y2);
    let dydx23 = (y3 - y2) / ((x3 - xdelta) - (x2 + xdelta));

    let segs = [
        corner(x0, ylow, dydx0, x01, y01, dydx01, c),
        corner(x01, y01, dydx01, x1s, y1s, dydx1s, c),
        corner(x1s, y1s, dydx1s, x2, y2, dydx2, c),
        corner(x2, y2, dydx2, x23, y23, dydx23, c),
        corner(x23, y23, dydx23, x3, ylow, dydx3, c),
    ];
    SmoothSegmentedFunction {
        seg_x: segs.iter().map(|s| s.0).collect(),
        seg_y: segs.iter().map(|s| s.1).collect(),
        x_lo: x0,
        x_hi: x3,
        y_lo: ylow,
        y_hi: ylow,
        dydx_lo: 0.0,
        dydx_hi: 0.0,
    }
}

// Knot and slope variable names mirror OpenSim's createFiberForceLengthCurve.
#[allow(clippy::similar_names, clippy::many_single_char_names)]
fn passive_force_length_curve() -> SmoothSegmentedFunction {
    let e_zero: f64 = 0.0;
    let e_iso: f64 = 0.7;
    let k_low = 0.2;
    let k_iso = 2.0 / (e_iso - e_zero);
    let c = scale_curviness(0.75);

    let x_zero = 1.0 + e_zero;
    let y_zero = 0.0;
    let x_iso = 1.0 + e_iso;
    let y_iso = 1.0;
    let delta_x = (0.1 * (1.0 / k_iso)).min(0.1 * (x_iso - x_zero));
    let x_low = x_zero + delta_x;
    let x_foot = x_zero + 0.5 * (x_low - x_zero);
    let y_low = 0.0 + k_low * (x_low - x_foot);

    let segs = [
        corner(x_zero, y_zero, 0.0, x_low, y_low, k_low, c),
        corner(x_low, y_low, k_low, x_iso, y_iso, k_iso, c),
    ];
    SmoothSegmentedFunction {
        seg_x: segs.iter().map(|s| s.0).collect(),
        seg_y: segs.iter().map(|s| s.1).collect(),
        x_lo: x_zero,
        x_hi: x_iso,
        y_lo: y_zero,
        y_hi: y_iso,
        dydx_lo: 0.0,
        dydx_hi: k_iso,
    }
}

// Knot and slope variable names mirror OpenSim's createFiberForceVelocityCurve.
#[allow(clippy::similar_names, clippy::many_single_char_names)]
fn force_velocity_curve() -> SmoothSegmentedFunction {
    let fmax_e = 1.4;
    let dydx_c = 0.0;
    let dydx_near_c = 0.25;
    let dydx_iso = 5.0;
    let dydx_e = 0.0;
    let dydx_near_e = 0.15;
    let cc = scale_curviness(0.6);
    let ce = scale_curviness(0.9);

    let (xc, yc) = (-1.0, 0.0);
    let x_near_c = -0.9;
    let y_near_c = yc + 0.5 * dydx_near_c * (x_near_c - xc) + 0.5 * dydx_c * (x_near_c - xc);
    let (x_iso, y_iso) = (0.0, 1.0);
    let (xe, ye) = (1.0, fmax_e);
    let x_near_e = 0.9;
    let y_near_e = ye + 0.5 * dydx_near_e * (x_near_e - xe) + 0.5 * dydx_e * (x_near_e - xe);

    let segs = [
        corner(xc, yc, dydx_c, x_near_c, y_near_c, dydx_near_c, cc),
        corner(x_near_c, y_near_c, dydx_near_c, x_iso, y_iso, dydx_iso, cc),
        corner(x_iso, y_iso, dydx_iso, x_near_e, y_near_e, dydx_near_e, ce),
        corner(x_near_e, y_near_e, dydx_near_e, xe, ye, dydx_e, ce),
    ];
    SmoothSegmentedFunction {
        seg_x: segs.iter().map(|s| s.0).collect(),
        seg_y: segs.iter().map(|s| s.1).collect(),
        x_lo: xc,
        x_hi: xe,
        y_lo: yc,
        y_hi: ye,
        dydx_lo: dydx_c,
        dydx_hi: dydx_e,
    }
}

/// Millard2012 default fiber-damping coefficient (`fiber_damping = 0.1`).
const FIBER_DAMPING: f64 = 0.1;

/// Minimum normalized fiber length OpenSim clamps to (`0.4441`).
const MIN_NORM_FIBER_LENGTH: f64 = 0.4441;

/// Intrinsic force-generating parameters for a Millard 2012 equilibrium muscle.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MillardMuscleParams {
    /// Max isometric force (N).
    pub f0: f64,
    /// Optimal fiber length (m).
    pub l0: f64,
    /// Tendon slack length (m).
    pub lts: f64,
    /// Pennation angle at optimal fiber length (rad).
    pub penn0: f64,
    /// Max contraction velocity in optimal fiber lengths per second (`gait2392`: `10.0`).
    pub vmax: f64,
}

// Preserve exact sqrt(a*a + b*b) arithmetic to match OpenSim's MuscleFixedWidthPennationModel.
#[allow(clippy::imprecise_flops)]
fn fiber_kinematics(p: MillardMuscleParams, mtu: f64, mtu_vel: f64) -> (f64, f64, f64) {
    let along_tendon = mtu - p.lts;
    let height = p.l0 * p.penn0.sin();
    let fiber_len = (along_tendon * along_tendon + height * height).sqrt();
    let cos_penn = if fiber_len > 1e-12 {
        along_tendon / fiber_len
    } else {
        1.0
    };
    let raw_norm_len = fiber_len / p.l0.max(1e-12);
    if raw_norm_len < MIN_NORM_FIBER_LENGTH {
        (MIN_NORM_FIBER_LENGTH, 0.0, cos_penn)
    } else {
        (
            raw_norm_len,
            cos_penn * mtu_vel / (p.l0 * p.vmax).max(1e-12),
            cos_penn,
        )
    }
}

/// Millard muscle force along the tendon/path in newtons (tension positive).
#[must_use]
pub fn millard_path_force(
    curves: &MillardCurves,
    p: MillardMuscleParams,
    mtu: f64,
    mtu_vel: f64,
    act: f64,
) -> f64 {
    let (norm_len, norm_vel, cos_penn) = fiber_kinematics(p, mtu, mtu_vel);
    let active = act * curves.active_fl(norm_len) * curves.force_velocity(norm_vel);
    let passive = curves.passive_fl(norm_len);
    let damping = FIBER_DAMPING * norm_vel;
    let force = p.f0 * (active + passive + damping) * cos_penn;
    if force < 0.0 { 0.0 } else { force }
}

/// Active-force gain per unit activation in the engine's negative-tension convention.
#[must_use]
pub fn millard_active_gain(
    curves: &MillardCurves,
    p: MillardMuscleParams,
    mtu: f64,
    mtu_vel: f64,
) -> f64 {
    let (norm_len, norm_vel, cos_penn) = fiber_kinematics(p, mtu, mtu_vel);
    -p.f0 * curves.active_fl(norm_len) * curves.force_velocity(norm_vel) * cos_penn
}

/// Passive + fiber-damping bias in the engine's negative-tension convention.
#[must_use]
pub fn millard_passive_bias(
    curves: &MillardCurves,
    p: MillardMuscleParams,
    mtu: f64,
    mtu_vel: f64,
) -> f64 {
    let (norm_len, norm_vel, cos_penn) = fiber_kinematics(p, mtu, mtu_vel);
    -p.f0 * (curves.passive_fl(norm_len) + FIBER_DAMPING * norm_vel) * cos_penn
}

/// Isometric Millard muscle force along the tendon/path (`mtu_vel == 0.0`).
#[must_use]
pub fn millard_isometric_path_force(
    curves: &MillardCurves,
    p: MillardMuscleParams,
    mtu: f64,
    act: f64,
) -> f64 {
    millard_path_force(curves, p, mtu, 0.0, act)
}

/// Stateful OpenSim `Millard2012EquilibriumMuscle` [`ActuatorPlugin`].
#[derive(Clone, Debug, PartialEq)]
pub struct MillardMusclePlugin {
    /// Intrinsic muscle force-generating parameters (`f0 < 0.0` auto-scales via `scale / acc0`).
    pub params: MillardMuscleParams,
    /// Auto-scaling numerator used only when `params.f0 < 0.0`.
    pub scale: Real,
    /// Optional explicit `[tau_act, tau_deact, smoothing_width]` override.
    pub dynprm: Option<[Real; 3]>,
}

impl MillardMusclePlugin {
    /// Construct a Millard 2012 muscle plugin with model-default activation time constants.
    #[must_use]
    pub const fn new(params: MillardMuscleParams) -> Self {
        Self {
            params,
            scale: 200.0,
            dynprm: None,
        }
    }

    /// Construct a Millard 2012 muscle plugin with explicit activation dynamics parameters.
    #[must_use]
    pub const fn with_dynprm(params: MillardMuscleParams, dynprm: [Real; 3]) -> Self {
        Self {
            params,
            scale: 200.0,
            dynprm: Some(dynprm),
        }
    }

    /// Evaluate the signed transmission force (tension negative, floored at `<= 0.0`).
    #[must_use]
    pub fn eval_force(&self, length: Real, velocity: Real, act: Real, acc0: Real) -> Real {
        let mut p = self.params;
        p.f0 = resolve_peak_force(p.f0, self.scale, acc0);
        -millard_path_force(default_millard_curves(), p, length, velocity, act)
    }
}

impl ActuatorPlugin for MillardMusclePlugin {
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
    use crate::muscle::attach_millard_muscle;
    use approx::assert_relative_eq;

    const MILLARD_XML: &str = r#"
<mujoco model="millard_plugin_test">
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
    fn curves_match_opensim_anchors() {
        let c = default_millard_curves();
        for (x, want) in [
            (0.5, 0.09853),
            (0.8, 0.87068),
            (1.0, 1.0),
            (1.2, 0.82368),
            (1.5, 0.40334),
        ] {
            assert!((c.active_fl(x) - want).abs() < 1e-4);
        }
        for (x, want) in [
            (1.0, 0.0),
            (1.2, 0.04969),
            (1.4, 0.26289),
            (1.6, 0.71707),
            (1.7, 1.0),
        ] {
            assert!((c.passive_fl(x) - want).abs() < 1e-4);
        }
        for (x, want) in [
            (-1.0, 0.0),
            (-0.5, 0.15809),
            (0.0, 1.0),
            (0.5, 1.33113),
            (1.0, 1.4),
        ] {
            assert!((c.force_velocity(x) - want).abs() < 1e-4);
        }
        // Extrapolation & NaN propagation
        assert_relative_eq!(c.active_fl(0.1), 0.0, epsilon = 1e-12);
        assert_relative_eq!(c.active_fl(2.5), 0.0, epsilon = 1e-12);
        assert!(c.passive_fl(2.0) > 1.0);
        assert!(c.active_fl(f64::NAN).is_nan());
    }

    #[test]
    fn gain_bias_and_path_force_agree() {
        let c = default_millard_curves();
        let p = MillardMuscleParams {
            f0: 1000.0,
            l0: 0.1,
            lts: 0.2,
            penn0: 0.2,
            vmax: 10.0,
        };
        let mtu = p.lts + 1.25 * p.l0;
        let vel = 0.15;
        let act = 0.6;
        let path = millard_path_force(c, p, mtu, vel, act);
        let assembled =
            -(millard_active_gain(c, p, mtu, vel) * act + millard_passive_bias(c, p, mtu, vel));
        assert_relative_eq!(path, assembled, epsilon = 1e-10);

        let iso = millard_isometric_path_force(c, p, mtu, act);
        assert_relative_eq!(
            iso,
            millard_path_force(c, p, mtu, 0.0, act),
            epsilon = 1e-12
        );

        // Min-fiber clamp freezes velocity; fast shortening floors tension at 0.
        assert_relative_eq!(
            millard_path_force(c, p, p.lts + 0.3 * p.l0, 0.5, 1.0),
            0.0,
            epsilon = 1e-12
        );
        assert_relative_eq!(
            millard_path_force(c, p, p.lts + p.l0, -1.0, 1.0),
            0.0,
            epsilon = 1e-12
        );
    }

    #[test]
    fn millard_plugin_runs_in_mujoco_pipeline() {
        let mut model = mujoco::load_model_xml_str(MILLARD_XML, None).expect("compile");
        let params = MillardMuscleParams {
            f0: 1200.0,
            l0: 0.1,
            lts: 0.2,
            penn0: 0.0,
            vmax: 10.0,
        };
        let plugin = MillardMusclePlugin::with_dynprm(params, [0.01, 0.04, 0.0]);
        assert_eq!(plugin.act_dim(), 1);
        let inst = attach_millard_muscle(&mut model, 0, plugin).expect("attach");
        assert!(
            model
                .actuator_plugin(inst)
                .and_then(|p| p.downcast_ref::<MillardMusclePlugin>())
                .is_some()
        );

        let mut data = mujoco::make_data(&model);
        data.qpos[0] = 0.3;
        data.act[0] = 0.5;
        data.ctrl[0] = 1.0;
        mujoco::forward(&model, &mut data);
        assert_relative_eq!(data.actuator_force[0], -600.0, epsilon = 1e-9);
        assert!(data.act_dot[0] > 0.0);

        mujoco::step(&model, &mut data);
        assert!(data.act[0] > 0.5);
        assert!(data.qvel[0] < 0.0);

        let default_dyn = MillardMusclePlugin::new(params);
        assert_relative_eq!(
            default_dyn.eval_force(0.3, 0.0, 1.0, 1.0),
            -1200.0,
            epsilon = 1e-9
        );

        // Gainprm helper attaches and downcasts cleanly.
        let mut from_gp = mujoco::load_model_xml_str(MILLARD_XML, None).expect("compile");
        from_gp.actuator_gainprm[2] = 1200.0;
        from_gp.actuator_gainprm[4] = 0.1;
        from_gp.actuator_gainprm[5] = 0.2;
        from_gp.actuator_gainprm[6] = 10.0;
        from_gp.actuator_gainprm[7] = 0.0;
        let names = ["m", "missing"];
        assert_eq!(
            crate::muscle::attach_millard_muscles_from_gainprm(&mut from_gp, &names),
            1
        );
        let attached = crate::muscle::millard_muscle_plugin(&from_gp, 0).expect("downcast");
        assert_relative_eq!(attached.params.f0, 1200.0, epsilon = 1e-12);
    }
}
