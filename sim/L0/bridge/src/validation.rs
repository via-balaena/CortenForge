//! Validation framework for physics examples and integration tests.
//!
//! Provides composable tracker structs that accumulate measurements over time
//! and produce pass/fail checks. Zero Bevy dependency — pure data structs
//! with `println!` formatting. A `NaN` sample fails every tracker's check, and
//! [`max_or_nan`], [`min_or_nan`], and [`max_abs_or_nan`] fold measurements so
//! that a `NaN` reaches any other check; [`debug_text_without_nan`] gives a
//! value's text for a whole-value comparison, or `None` where the text shows a
//! `NaN`.

use nalgebra::{DMatrix, Vector3};

/// A single validation check result.
#[derive(Debug, Clone)]
pub struct Check {
    /// Short label for this check (e.g. "Period", "Energy", "Limits").
    pub name: &'static str,
    /// Whether the check passed.
    pub pass: bool,
    /// Pre-formatted detail string (units, values, thresholds).
    pub detail: String,
}

// ── Period Tracker ──────────────────────────────────────────────────────────

/// Tracks zero crossings of a scalar signal for period measurement.
///
/// Uses linear interpolation between consecutive samples for sub-frame
/// precision and detects positive-to-negative zero crossings only (one per full
/// period for an oscillating signal).
#[derive(Debug, Clone)]
pub struct PeriodTracker {
    last_value: f64,
    last_time: f64,
    initialized: bool,
    crossings: Vec<f64>,
    saw_nan: bool,
}

impl PeriodTracker {
    /// Create a new period tracker with no recorded crossings.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_value: 0.0,
            last_time: 0.0,
            initialized: false,
            crossings: Vec::new(),
            saw_nan: false,
        }
    }

    /// Feed a new sample. Call once per frame with the current value and time.
    ///
    /// - Time going backwards (sim reset): sample is skipped.
    /// - First call: stores initial state, no crossing possible.
    /// - A `NaN` value or time: [`Self::check`] fails from then on.
    pub fn sample(&mut self, value: f64, time: f64) {
        self.saw_nan |= value.is_nan() || time.is_nan();
        if !self.initialized {
            self.last_value = value;
            self.last_time = time;
            self.initialized = true;
            return;
        }

        if time <= self.last_time {
            return;
        }

        if self.last_value > 0.0 && value <= 0.0 {
            let denom = self.last_value - value;
            if denom.abs() > 1e-15 {
                let frac = self.last_value / denom;
                let t_cross = self.last_time + frac * (time - self.last_time);
                self.crossings.push(t_cross);
            }
        }

        self.last_value = value;
        self.last_time = time;
    }

    /// Compute the average period from recorded zero crossings.
    /// Returns `None` if fewer than 2 crossings were recorded.
    #[must_use]
    pub fn measured_period(&self) -> Option<f64> {
        if self.crossings.len() < 2 {
            return None;
        }
        let periods: Vec<f64> = self.crossings.windows(2).map(|w| w[1] - w[0]).collect();
        let sum: f64 = periods.iter().sum();
        // Crossing counts are bounded by realistic simulation step counts; exact in f64.
        #[allow(clippy::cast_precision_loss)]
        Some(sum / periods.len() as f64)
    }

    /// Number of zero crossings recorded so far.
    #[must_use]
    pub const fn crossing_count(&self) -> usize {
        self.crossings.len()
    }

    /// Check measured period against expected, with a percentage threshold.
    #[must_use]
    pub fn check(&self, expected: f64, threshold_pct: f64) -> Check {
        if self.saw_nan {
            return Check {
                name: "Period",
                pass: false,
                detail: "a NaN sample".to_string(),
            };
        }
        self.measured_period().map_or_else(
            || Check {
                name: "Period",
                pass: false,
                detail: format!(
                    "insufficient zero crossings ({} recorded, need >= 2)",
                    self.crossings.len()
                ),
            },
            |measured| {
                let err_pct = ((measured - expected) / expected).abs() * 100.0;
                Check {
                    name: "Period",
                    pass: err_pct < threshold_pct,
                    detail: format!(
                        "measured={measured:.4}s  expected={expected:.4}s  error={err_pct:.2}%"
                    ),
                }
            },
        )
    }
}

impl Default for PeriodTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Energy Monotonicity Tracker ─────────────────────────────────────────────

/// Tracks energy to verify monotonic decrease (for damped systems).
#[derive(Debug, Clone)]
pub struct EnergyMonotonicityTracker {
    prev: Option<f64>,
    max_increase: f64,
}

impl EnergyMonotonicityTracker {
    /// Create a new energy monotonicity tracker with no recorded samples.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            prev: None,
            max_increase: 0.0,
        }
    }

    /// Feed a new energy sample. A `NaN` energy makes [`Self::max_increase`] `NaN`.
    pub fn sample(&mut self, energy: f64) {
        let increase = energy - self.prev.unwrap_or(energy);
        self.max_increase = max_or_nan(self.max_increase, increase);
        self.prev = Some(energy);
    }

    /// The largest single-frame energy increase observed.
    #[must_use]
    pub const fn max_increase(&self) -> f64 {
        self.max_increase
    }

    /// Check that energy never increased by more than `threshold` (in Joules).
    #[must_use]
    pub fn check(&self, threshold: f64) -> Check {
        Check {
            name: "Energy",
            pass: self.max_increase < threshold,
            detail: format!("max increase={:.2e}J", self.max_increase),
        }
    }
}

impl Default for EnergyMonotonicityTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Limit Tracker ───────────────────────────────────────────────────────────

/// Tracks joint or tendon limit violations over time.
#[derive(Debug, Clone)]
pub struct LimitTracker {
    max_violation: f64,
}

impl LimitTracker {
    /// Create a new limit tracker with no recorded violations.
    #[must_use]
    pub const fn new() -> Self {
        Self { max_violation: 0.0 }
    }

    /// Feed a new position sample with allowed range `[lo, hi]`.
    pub fn sample(&mut self, value: f64, lo: f64, hi: f64) {
        let violation = max_or_nan(max_or_nan(value - hi, lo - value), 0.0);
        self.max_violation = max_or_nan(self.max_violation, violation);
    }

    /// The largest violation observed (in meters or radians).
    #[must_use]
    pub const fn max_violation(&self) -> f64 {
        self.max_violation
    }

    /// Check that violations never exceeded `threshold`.
    #[must_use]
    pub fn check(&self, threshold: f64) -> Check {
        Check {
            name: "Limits",
            pass: self.max_violation < threshold,
            detail: format!("max violation={:.6}m", self.max_violation),
        }
    }
}

impl Default for LimitTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Quaternion Norm Tracker ─────────────────────────────────────────────────

/// Tracks quaternion norm deviation from 1.0 over time.
#[derive(Debug, Clone)]
pub struct QuaternionNormTracker {
    max_deviation: f64,
}

impl QuaternionNormTracker {
    /// Create a new quaternion norm tracker with no recorded samples.
    #[must_use]
    pub const fn new() -> Self {
        Self { max_deviation: 0.0 }
    }

    /// Feed a quaternion sample `(w, x, y, z)`.
    pub fn sample(&mut self, w: f64, x: f64, y: f64, z: f64) {
        let norm = (w * w + x * x + y * y + z * z).sqrt();
        self.max_deviation = max_or_nan(self.max_deviation, (norm - 1.0).abs());
    }

    /// The largest deviation of `‖q‖` from 1.0 observed.
    #[must_use]
    pub const fn max_deviation(&self) -> f64 {
        self.max_deviation
    }

    /// Check that quaternion norm never deviated by more than `threshold`.
    #[must_use]
    pub fn check(&self, threshold: f64) -> Check {
        Check {
            name: "Quat norm",
            pass: self.max_deviation < threshold,
            detail: format!("max deviation={:.2e}", self.max_deviation),
        }
    }
}

impl Default for QuaternionNormTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Energy Conservation Tracker ─────────────────────────────────────────────

/// Tracks energy drift from the initial value (for undamped/low-damped systems).
#[derive(Debug, Clone)]
pub struct EnergyConservationTracker {
    initial: Option<f64>,
    max_drift: f64,
}

/// Alias for [`EnergyConservationTracker`].
pub type EnergyTracker = EnergyConservationTracker;

impl EnergyConservationTracker {
    /// Create a new energy conservation tracker with no recorded samples.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            initial: None,
            max_drift: 0.0,
        }
    }

    /// Feed a new energy sample. The first sample sets the reference value.
    pub fn sample(&mut self, energy: f64) {
        match self.initial {
            None => self.initial = Some(energy),
            Some(initial) => {
                self.max_drift = max_or_nan(self.max_drift, (energy - initial).abs());
            }
        }
    }

    /// The largest absolute drift from the initial energy value.
    #[must_use]
    pub const fn max_drift(&self) -> f64 {
        self.max_drift
    }

    /// The initial energy value (first sample), if any.
    #[must_use]
    pub const fn initial_energy(&self) -> Option<f64> {
        self.initial
    }

    /// Check that energy drift stays below `threshold_pct` of the initial value.
    #[must_use]
    pub fn check(&self, threshold_pct: f64) -> Check {
        match self.initial {
            None => Check {
                name: "Energy conservation",
                pass: true,
                detail: "no samples recorded".to_string(),
            },
            Some(initial) if initial.abs() < 1e-15 => Check {
                name: "Energy conservation",
                pass: false,
                detail: "initial energy ≈ 0, cannot compute percentage drift".to_string(),
            },
            Some(initial) => {
                let drift_pct = (self.max_drift / initial.abs()) * 100.0;
                Check {
                    name: "Energy conservation",
                    pass: drift_pct < threshold_pct,
                    detail: format!(
                        "max drift={:.4}J ({drift_pct:.4}% of E0={initial:.4}J)",
                        self.max_drift
                    ),
                }
            }
        }
    }
}

impl Default for EnergyConservationTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Momentum Tracker ────────────────────────────────────────────────────────

/// Tracks 3D linear or angular momentum conservation relative to the first sample.
#[derive(Debug, Clone)]
pub struct MomentumTracker {
    initial: Option<Vector3<f64>>,
    max_drift: f64,
}

impl MomentumTracker {
    /// Create a new momentum tracker with no recorded samples.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            initial: None,
            max_drift: 0.0,
        }
    }

    /// Feed a 3D momentum vector sample. Any `NaN` component makes [`Self::max_drift`] `NaN`.
    pub fn sample(&mut self, momentum: Vector3<f64>) {
        if momentum.iter().any(|v| v.is_nan()) {
            self.max_drift = f64::NAN;
            return;
        }
        match self.initial {
            None => self.initial = Some(momentum),
            Some(initial) => {
                let drift = (momentum - initial).norm();
                self.max_drift = max_or_nan(self.max_drift, drift);
            }
        }
    }

    /// Maximum Euclidean norm drift observed relative to the initial momentum vector.
    #[must_use]
    pub const fn max_drift(&self) -> f64 {
        self.max_drift
    }

    /// Initial momentum sample, if any.
    #[must_use]
    pub const fn initial_momentum(&self) -> Option<Vector3<f64>> {
        self.initial
    }

    /// Check that Euclidean momentum drift stayed strictly below `threshold`.
    #[must_use]
    pub fn check(&self, threshold: f64) -> Check {
        Check {
            name: "Momentum",
            pass: self.max_drift < threshold,
            detail: format!("max drift={:.2e}", self.max_drift),
        }
    }
}

impl Default for MomentumTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Equilibrium Tracker ─────────────────────────────────────────────────────

/// Tracks whether a scalar signal converges to an expected equilibrium value
/// over a trailing time window.
#[derive(Debug, Clone)]
pub struct EquilibriumTracker {
    window_duration: f64,
    samples: Vec<(f64, f64)>,
    saw_nan: bool,
}

impl EquilibriumTracker {
    /// Create a new equilibrium tracker with the given trailing window duration.
    #[must_use]
    pub const fn new(window_duration: f64) -> Self {
        Self {
            window_duration,
            samples: Vec::new(),
            saw_nan: false,
        }
    }

    /// Feed a new sample with its timestamp.
    pub fn sample(&mut self, value: f64, time: f64) {
        self.saw_nan |= value.is_nan() || time.is_nan();
        self.samples.push((time, value));
        let cutoff = time - self.window_duration;
        self.samples.retain(|&(t, _)| t >= cutoff);
    }

    /// Mean value over the trailing window, or `None` if empty.
    #[must_use]
    pub fn mean(&self) -> Option<f64> {
        if self.samples.is_empty() {
            return None;
        }
        // Window sample counts are bounded by realistic simulation lengths; exact in f64.
        #[allow(clippy::cast_precision_loss)]
        let mean = self.samples.iter().map(|&(_, v)| v).sum::<f64>() / self.samples.len() as f64;
        Some(mean)
    }

    /// Number of samples currently retained in the trailing window.
    #[must_use]
    pub const fn sample_count(&self) -> usize {
        self.samples.len()
    }

    /// Check that the trailing-window mean is within `tolerance_pct`% of `expected`.
    #[must_use]
    pub fn check(&self, expected: f64, tolerance_pct: f64) -> Check {
        if self.saw_nan {
            return Check {
                name: "Equilibrium",
                pass: false,
                detail: "a NaN sample".to_string(),
            };
        }
        match self.mean() {
            None => Check {
                name: "Equilibrium",
                pass: false,
                detail: "no samples in trailing window".to_string(),
            },
            Some(_) if expected.abs() < 1e-15 => Check {
                name: "Equilibrium",
                pass: false,
                detail: "expected equilibrium ≈ 0, cannot compute percentage error".to_string(),
            },
            Some(mean) => {
                let err_pct = ((mean - expected) / expected).abs() * 100.0;
                Check {
                    name: "Equilibrium",
                    pass: err_pct < tolerance_pct,
                    detail: format!("mean={mean:.4}  expected={expected:.4}  error={err_pct:.2}%"),
                }
            }
        }
    }
}

// ── Quaternion Utilities ────────────────────────────────────────────────────

/// Compute the rotation angle (in radians, in `[0, pi]`) from quaternion
/// components `(w, x, y, z)`.
#[inline]
#[must_use]
pub fn quat_rotation_angle(w: f64, x: f64, y: f64, z: f64) -> f64 {
    let sin_half = (x * x + y * y + z * z).sqrt();
    2.0 * sin_half.atan2(w.abs())
}

// ── NaN-propagating extremes ────────────────────────────────────────────────

/// The larger of `a` and `b`, or `NaN` when either operand is `NaN`.
#[inline]
#[must_use]
pub const fn max_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

/// The `{:#?}` text of `value`, or `None` if the formatted output contains `NaN`.
#[must_use]
pub fn debug_text_without_nan<T: std::fmt::Debug + ?Sized>(value: &T) -> Option<String> {
    let text = format!("{value:#?}");
    (!text.contains("NaN")).then_some(text)
}

/// The smaller of `a` and `b`, or `NaN` when either operand is `NaN`.
#[inline]
#[must_use]
pub const fn min_or_nan(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.min(b)
    }
}

/// The largest absolute value, `0.0` for an empty iterator, or `NaN` if any
/// value is `NaN`.
#[must_use]
pub fn max_abs_or_nan<'a>(values: impl IntoIterator<Item = &'a f64>) -> f64 {
    values.into_iter().fold(0.0, |m, v| max_or_nan(m, v.abs()))
}

/// Maximum entrywise relative error between two dense matrices `a` and `b`,
/// returning `(max_err, (row, col))`.
///
/// Relative error uses `denom = |a|.max(|b|).max(floor)`. If shapes differ or
/// any entry is `NaN` / non-finite difference, returns `f64::NAN` at the first
/// offending location (or `(0, 0)` on shape mismatch).
#[must_use]
pub fn max_relative_error(a: &DMatrix<f64>, b: &DMatrix<f64>, floor: f64) -> (f64, (usize, usize)) {
    if a.nrows() != b.nrows() || a.ncols() != b.ncols() {
        return (f64::NAN, (0, 0));
    }
    let mut max_err = 0.0_f64;
    let mut max_loc = (0, 0);
    for r in 0..a.nrows() {
        for c in 0..a.ncols() {
            let va = a[(r, c)];
            let vb = b[(r, c)];
            let denom = va.abs().max(vb.abs()).max(floor);
            let difference = (va - vb).abs();
            let err = if difference.to_bits() == 0 {
                0.0
            } else {
                difference / denom
            };
            if err.is_nan() {
                return (err, (r, c));
            }
            if err > max_err {
                max_err = err;
                max_loc = (r, c);
            }
        }
    }
    (max_err, max_loc)
}

// ── Report formatting ───────────────────────────────────────────────────────

/// Print a formatted validation report and return whether all checks passed.
#[must_use]
pub fn print_report(title: &str, checks: &[Check]) -> bool {
    let bar = "=".repeat(title.len() + 8);
    println!("\n=== {title} ===");
    let name_width = checks.iter().map(|c| c.name.len()).max().unwrap_or(0);
    for check in checks {
        let status = if check.pass { "PASS" } else { "FAIL" };
        println!(
            "  {:width$}  {}  {status}",
            format!("{}:", check.name),
            check.detail,
            width = name_width + 1,
        );
    }
    println!("{bar}\n");
    all_passed(checks)
}

/// Check whether all checks passed without printing.
#[must_use]
pub fn all_passed(checks: &[Check]) -> bool {
    checks.iter().all(|c| c.pass)
}

#[cfg(test)]
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    #[test]
    fn period_tracker_basic() {
        let mut t = PeriodTracker::default();
        for i in 0..500 {
            let time = f64::from(i) * 0.01;
            let value = (2.0 * std::f64::consts::PI * time).sin();
            t.sample(value, time);
        }
        let period = t.measured_period().unwrap_or(0.0);
        assert!(
            (period - 1.0).abs() < 0.01,
            "period={period}, expected ~1.0"
        );
        assert!(t.check(1.0, 2.0).pass);
    }

    #[test]
    fn period_tracker_no_crossings() {
        let t = PeriodTracker::new();
        assert!(t.measured_period().is_none());
        let check = t.check(1.0, 2.0);
        assert!(!check.pass);
        assert!(check.detail.contains("insufficient"));
    }

    #[test]
    fn period_tracker_time_backwards() {
        let mut t = PeriodTracker::new();
        t.sample(1.0, 1.0);
        t.sample(-1.0, 0.5);
        t.sample(-1.0, 2.0);
        assert_eq!(t.crossing_count(), 1);
    }

    #[test]
    fn energy_monotonicity_decreasing_and_spike() {
        let mut e = EnergyMonotonicityTracker::default();
        assert!(e.check(1e-6).pass);
        for i in (0..100).rev() {
            e.sample(f64::from(i));
        }
        assert!(e.max_increase() <= 0.0);
        assert!(e.check(1e-6).pass);

        let mut e2 = EnergyMonotonicityTracker::new();
        e2.sample(10.0);
        e2.sample(9.0);
        e2.sample(11.0);
        assert!((e2.max_increase() - 2.0).abs() < 1e-10);
        assert!(!e2.check(1.0).pass);
    }

    #[test]
    fn limit_tracker_within_and_violation() {
        let mut l = LimitTracker::default();
        assert!(l.check(0.001).pass);
        for i in 0..100 {
            let v = (f64::from(i) - 50.0) * 0.01;
            l.sample(v, -1.0, 1.0);
        }
        assert!(l.max_violation() < 1e-10);
        assert!(l.check(0.001).pass);

        l.sample(1.5, -1.0, 1.0);
        assert!((l.max_violation() - 0.5).abs() < 1e-10);
        assert!(!l.check(0.001).pass);
    }

    #[test]
    fn quat_norm_tracker_unit_and_drift() {
        let mut q = QuaternionNormTracker::default();
        assert!(q.check(1e-10).pass);
        q.sample(1.0, 0.0, 0.0, 0.0);
        q.sample(
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
            0.0,
            0.0,
        );
        assert!(q.max_deviation() < 1e-15);
        assert!(q.check(1e-10).pass);

        q.sample(1.001, 0.0, 0.0, 0.0);
        assert!((q.max_deviation() - 0.001).abs() < 1e-10);
        assert!(!q.check(1e-10).pass);
        assert!(q.check(0.01).pass);
    }

    #[test]
    fn energy_conservation_stable_drift_and_zero() {
        let mut e = EnergyConservationTracker::default();
        assert!(e.initial_energy().is_none());
        assert!(e.check(0.5).pass);
        for i in 0..100 {
            let energy = 10.0 + 0.001 * (f64::from(i) * 0.1).sin();
            e.sample(energy);
        }
        assert!(e.initial_energy().is_some());
        assert!(e.max_drift() < 0.002);
        assert!(e.check(0.5).pass);

        let mut e2 = EnergyTracker::new();
        e2.sample(10.0);
        e2.sample(9.0);
        assert!((e2.max_drift() - 1.0).abs() < 1e-10);
        assert!(!e2.check(0.5).pass);
        assert!(e2.check(15.0).pass);

        let mut e0 = EnergyTracker::new();
        e0.sample(0.0);
        e0.sample(0.1);
        assert!(!e0.check(0.5).pass);
    }

    #[test]
    fn momentum_tracker_conservation_and_nan() {
        let mut m = MomentumTracker::default();
        assert!(m.initial_momentum().is_none());
        assert!(m.check(1e-6).pass);
        m.sample(Vector3::new(1.0, 2.0, 3.0));
        assert_eq!(m.initial_momentum(), Some(Vector3::new(1.0, 2.0, 3.0)));
        m.sample(Vector3::new(1.0, 2.0 + 1e-4, 3.0));
        assert!((m.max_drift() - 1e-4).abs() < 1e-12);
        assert!(m.check(1e-3).pass);
        assert!(!m.check(1e-5).pass);

        m.sample(Vector3::new(1.0, f64::NAN, 3.0));
        assert!(m.max_drift().is_nan());
        assert!(!m.check(1e6).pass);
    }

    #[test]
    fn equilibrium_tracker_converges_and_edge_cases() {
        let empty = EquilibriumTracker::new(5.0);
        assert_eq!(empty.sample_count(), 0);
        assert!(!empty.check(-0.245, 5.0).pass);

        let mut e = EquilibriumTracker::new(5.0);
        for i in 0..1000 {
            let t = f64::from(i) * 0.02;
            let decay = (-0.3 * t).exp();
            let value = -0.245 + 0.5 * decay * (6.0 * t).sin();
            e.sample(value, t);
        }
        assert!(e.sample_count() > 0);
        assert!(e.check(-0.245, 5.0).pass);
        assert!(!e.check(0.0, 5.0).pass);
    }

    #[test]
    fn quat_rotation_angle_known_values() {
        assert!(quat_rotation_angle(1.0, 0.0, 0.0, 0.0).abs() < 1e-15);
        let half = std::f64::consts::FRAC_PI_4;
        assert!(
            (quat_rotation_angle(half.cos(), half.sin(), 0.0, 0.0) - std::f64::consts::FRAC_PI_2)
                .abs()
                < 1e-12
        );
        assert!((quat_rotation_angle(0.0, 0.0, 0.0, 1.0) - std::f64::consts::PI).abs() < 1e-12);
    }

    #[test]
    fn print_report_and_all_passed() {
        let pass_checks = vec![
            Check {
                name: "A",
                pass: true,
                detail: "ok".to_string(),
            },
            Check {
                name: "LongName",
                pass: true,
                detail: "ok".to_string(),
            },
        ];
        assert!(print_report("Pass Suite", &pass_checks));

        let fail_checks = vec![
            Check {
                name: "A",
                pass: true,
                detail: "ok".to_string(),
            },
            Check {
                name: "B",
                pass: false,
                detail: "bad".to_string(),
            },
        ];
        assert!(!print_report("Fail Suite", &fail_checks));
    }

    #[test]
    fn nan_helpers_propagate_nan() {
        for (a, b) in [(f64::NAN, 1.0), (1.0, f64::NAN), (f64::NAN, f64::NAN)] {
            assert!(max_or_nan(a, b).is_nan());
            assert!(min_or_nan(a, b).is_nan());
        }
        assert_eq!(max_or_nan(-2.0, 3.0), 3.0);
        assert_eq!(min_or_nan(-2.0, 3.0), -2.0);
        assert_eq!(debug_text_without_nan(&[1.0, f64::NAN]), None);
        assert!(debug_text_without_nan(&[1.0, 2.0]).is_some());

        let m = nalgebra::DMatrix::from_row_slice(2, 2, &[1.0, -4.0, f64::NAN, 2.0]);
        assert!(max_abs_or_nan(&m).is_nan());
        assert_eq!(max_abs_or_nan(&[-3.0, 2.0]), 3.0);
        assert_eq!(max_abs_or_nan(&[] as &[f64]), 0.0);
    }

    #[test]
    fn a_nan_sample_fails_every_tracker() {
        let mut energy = EnergyMonotonicityTracker::new();
        energy.sample(f64::NAN);
        assert!(!energy.check(1.0).pass);

        let mut limits = LimitTracker::new();
        limits.sample(f64::NAN, -1.0, 1.0);
        assert!(!limits.check(0.001).pass);

        let mut quat = QuaternionNormTracker::new();
        quat.sample(f64::NAN, 0.0, 0.0, 0.0);
        assert!(!quat.check(1e-10).pass);

        let mut conserved = EnergyConservationTracker::new();
        conserved.sample(10.0);
        conserved.sample(f64::NAN);
        assert!(!conserved.check(0.5).pass);

        let mut eq = EquilibriumTracker::new(1.0);
        eq.sample(f64::NAN, 0.0);
        eq.sample(2.0, 2.0);
        assert!(!eq.check(2.0, 1.0).pass);

        let mut p = PeriodTracker::new();
        p.sample(1.0, 0.0);
        p.sample(f64::NAN, 0.5);
        assert!(!p.check(1.0, 2.0).pass);
    }
}
