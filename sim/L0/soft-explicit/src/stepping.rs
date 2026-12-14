//! The stepping loop, written once for every executor (plan §15c, §15f,
//! §16e).
//!
//! It holds the order of a step's phases, the stable time step, the
//! monitors, the stop on a non-finite read, and the generic validity gates.

use crate::executor::{Executor, Monitors, ObstacleError};
use crate::rigid::{BodySample, BodyState, RigidBody};

/// How the loop steps. [`StepperConfig::new`] gives the plan's values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepperConfig {
    /// The fraction of the stability limit the step uses (plan §15c: 0.9).
    pub safety: f64,
    /// Mass-proportional damping `α` (plan §15c).
    pub damping: f64,
    /// Steps between re-estimates of the stable step (plan §15c: 500).
    pub reestimate_every: u64,
    /// The largest factor the step may grow by at a re-estimate (1.05).
    pub growth_limit: f64,
    /// Steps between monitor reads (plan §16e: 100).
    pub monitor_every: u64,
    /// Power iterations per estimate, each from the same fixed start.
    /// `tube_release` checks this count on the 10k tube, at rest and loaded,
    /// against a converged estimate (plan §16m).
    pub power_iterations: usize,
}

impl StepperConfig {
    /// The plan's values, with mass damping `damping`.
    #[must_use]
    pub const fn new(damping: f64) -> Self {
        Self {
            safety: 0.9,
            damping,
            reestimate_every: 500,
            growth_limit: 1.05,
            monitor_every: 100,
            power_iterations: 100,
        }
    }

    /// The stable step for a vector with stiffness quotient `ω²` and viscous
    /// damping quotient `γ` (a [`crate::executor::TopMode`]): `safety` times
    /// central differences' limit with the damping force at the lagging
    /// half-step velocity, the smaller positive root of `ω² Δt² + 2γ Δt = 4`
    /// (plan §16p), `Δt = 4 / (γ + √(γ² + 4ω²))`.
    ///
    /// It is `2/ω (√(1 + ξ²) − ξ)` with `ξ = γ/(2ω)`, written so that it also
    /// holds where the stiffness quotient is zero (`2/γ`) or negative. Where
    /// `γ² + 4ω² < 0` the vector sets no limit at all, and this is not finite,
    /// which stops the loop. The kinematic contact law adds nothing to it
    /// (plan §16o).
    #[must_use]
    pub fn stable_step(&self, omega_squared: f64, damping_quotient: f64) -> f64 {
        let root = damping_quotient
            .mul_add(damping_quotient, 4.0 * omega_squared)
            .sqrt();
        4.0 * self.safety / (damping_quotient + root)
    }

    /// The step after a re-estimate: the new limit when it is smaller (the
    /// step shrinks at once), and at most `growth_limit` times the current
    /// step when it is larger (plan §15c).
    #[must_use]
    pub fn next_step(&self, current: f64, limit: f64) -> f64 {
        limit.min(current * self.growth_limit)
    }
}

/// One monitor read, with when it was taken.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The time after the step the read followed.
    pub time: f64,
    /// Steps taken so far.
    pub step: u64,
    /// The step size in use.
    pub dt: f64,
    /// What was read.
    pub monitors: Monitors,
}

/// Why a run stopped early.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum RunError {
    /// A monitor read, or a re-estimate of the stable step, was not finite:
    /// the run blew up. An explicit check on the host, since a shader may not
    /// propagate `NaN` (plan §13d rule 2).
    #[error("a monitor read or step estimate at step {step} (time {time}) is not finite")]
    NonFinite {
        /// The step of the read.
        step: u64,
        /// Its time.
        time: f64,
    },
    /// The executor does not read a step's contact totals, so it cannot
    /// carry a free body.
    #[error("the executor does not read step {step}'s contact totals; it cannot carry a free body")]
    Uncoupled {
        /// The step.
        step: u64,
    },
}

/// A free body coupled to the run as its obstacle (plan §6a).
#[derive(Clone, Debug)]
struct Coupling {
    body: RigidBody,
    state: BodyState,
    /// The pocket's force and moment on the body over the last step, from
    /// which the next step's end is predicted; zero before the first.
    force: [f64; 3],
    moment: [f64; 3],
    samples: Vec<BodySample>,
}

/// The loop over an executor.
#[derive(Debug)]
pub struct Stepper<E> {
    executor: E,
    config: StepperConfig,
    dt: f64,
    time: f64,
    steps: u64,
    omega_squared: f64,
    damping_quotient: f64,
    estimates: u64,
    window: bool,
    samples: Vec<Sample>,
    coupling: Option<Coupling>,
}

impl<E: Executor> Stepper<E> {
    /// Start a run at time `start`: estimate the stable step.
    ///
    /// # Panics
    /// If the estimate at the start is not a positive, finite step: the
    /// model itself is broken.
    pub fn new(executor: E, config: StepperConfig, start: f64) -> Self {
        let mut stepper = Self {
            executor,
            config,
            dt: 0.0,
            time: start,
            steps: 0,
            omega_squared: 0.0,
            damping_quotient: 0.0,
            estimates: 0,
            window: false,
            samples: Vec::new(),
            coupling: None,
        };
        stepper.dt = stepper.estimate().unwrap_or(f64::NAN);
        assert!(
            stepper.dt > 0.0,
            "the stable step at the start is not positive and finite; ω² = {}",
            stepper.omega_squared
        );
        stepper
    }

    /// Estimate the mode that sets the stable step, at `β = 2/Δt` for the
    /// current step (plan §16p), and return the stable step, or `None` if it
    /// is not positive and finite.
    ///
    /// At the start there is no step yet: the elastic top mode gives a first
    /// one, and the mode is estimated again at it. Always, since the elastic
    /// top mode can have no viscous damping of its own while a vector below
    /// it has a great deal (for an elastic material the two estimates agree).
    fn estimate(&mut self) -> Option<f64> {
        if self.dt > 0.0 {
            return self.estimate_at(2.0 / self.dt);
        }
        let first = self.estimate_at(0.0)?;
        self.estimate_at(2.0 / first)
    }

    /// One estimate from the fixed start, at viscous weight `β`.
    fn estimate_at(&mut self, viscous_weight: f64) -> Option<f64> {
        let perturbation = self.executor.epsilon().sqrt() * self.executor.shortest_edge();
        let top = self.executor.estimate_top_mode(
            self.config.power_iterations,
            perturbation,
            viscous_weight,
        );
        (self.omega_squared, self.damping_quotient) = (top.omega_squared, top.damping_quotient);
        self.estimates += 1;
        let dt = self
            .config
            .stable_step(self.omega_squared, self.damping_quotient);
        (dt.is_finite() && dt > 0.0).then_some(dt)
    }

    /// Couple a free body to the run as its obstacle, from the next step on
    /// (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6a). `state` is the body's pose
    /// now, and its velocity and angular momentum over the step before, at
    /// the half step, as the nodes' are ([`RigidBody::start_state`] gives
    /// them for a body with no contact on it). The pocket's force on it over
    /// the step before is taken as zero.
    ///
    /// Each step then runs §6a's four steps:
    ///
    /// 1. **Predict** the body's pose at the step's end from its velocity,
    ///    gravity, and the pocket's force and moment over the step before.
    /// 2. **The soft step**, with the obstacle posed at the body's pose and
    ///    the prediction (`Executor::set_step_poses`).
    /// 3. **Read the step's contact totals** (`Executor::step_contact`); the
    ///    body gets their negatives.
    /// 4. **Advance the body** with them ([`RigidBody::step`]).
    ///
    /// The body's every step is recorded ([`Stepper::body_samples`]).
    ///
    /// # Errors
    /// An [`ObstacleError`] if the executor does not take step poses, or the
    /// pose is not a unit quaternion with a finite translation.
    pub fn couple(&mut self, body: RigidBody, state: BodyState) -> Result<(), ObstacleError> {
        self.executor.set_step_poses(state.pose, state.pose)?;
        self.coupling = Some(Coupling {
            body,
            state,
            force: [0.0; 3],
            moment: [0.0; 3],
            samples: Vec::new(),
        });
        Ok(())
    }

    /// One step: the phases in plan §15f's order, then the window sums and
    /// the monitors when due. With a body coupled, the body is predicted
    /// before the phases and advanced after them ([`Stepper::couple`]).
    ///
    /// # Errors
    /// [`RunError::NonFinite`] if a monitor read, a re-estimate of the
    /// stable step, or a coupled body's predicted pose is not finite;
    /// [`RunError::Uncoupled`] if the executor does not read the step's
    /// contact totals for a coupled body.
    pub fn step(&mut self) -> Result<(), RunError> {
        if self.steps > 0 && self.steps.is_multiple_of(self.config.reestimate_every) {
            let limit = self.estimate().ok_or(RunError::NonFinite {
                step: self.steps,
                time: self.time,
            })?;
            self.dt = self.config.next_step(self.dt, limit);
        }
        let (dt, damping) = (self.dt, self.config.damping);
        let e = &mut self.executor;
        let non_finite = RunError::NonFinite {
            step: self.steps,
            time: self.time,
        };
        // A coupled body's free pose: a step on with no contact on it.
        let free = if let Some(c) = &self.coupling {
            let free = c.body.step(&c.state, [0.0; 3], [0.0; 3], dt).pose;
            e.set_step_poses(c.state.pose, free)
                .map_err(|_| non_finite)?;
            Some(free)
        } else {
            None
        };
        e.element_dilations();
        e.gather_volume_changes();
        e.nodal_pressures();
        e.element_forces();
        e.gather_forces();
        // Its prediction: moving with the nodes it holds there, at their
        // forces now (plan §6a).
        let predicted = if let (Some(c), Some(free)) = (&self.coupling, free) {
            let held = e
                .held_mass(self.time, dt, damping)
                .ok_or(RunError::Uncoupled { step: self.steps })?;
            let predicted = c.body.held_prediction(free, &held);
            if predicted != free {
                e.set_step_poses(c.state.pose, predicted)
                    .map_err(|_| non_finite)?;
            }
            Some(predicted)
        } else {
            None
        };
        e.contact(self.time, dt, damping);
        e.integrate(dt, damping);
        e.boundary_conditions(dt, damping);
        if self.window {
            e.accumulate();
        }
        if let (Some(c), Some(predicted)) = (&mut self.coupling, predicted) {
            let contact = e
                .step_contact()
                .ok_or(RunError::Uncoupled { step: self.steps })?;
            let force = contact.force.map(|f| -f);
            let moment = contact.moment.map(|m| -m);
            c.state = c.body.step(&c.state, force, moment, dt);
            (c.force, c.moment) = (force, moment);
            c.samples.push(BodySample {
                time: self.time + dt,
                step: self.steps + 1,
                dt,
                state: c.state,
                predicted,
                force,
                moment,
                normal_force: contact.normal_force,
                acceleration: c.body.acceleration(force),
            });
        }
        self.time += dt;
        self.steps += 1;
        if self.steps.is_multiple_of(self.config.monitor_every) {
            self.read()?;
        }
        Ok(())
    }

    /// Read the monitors now, and stop if a value is not finite.
    fn read(&mut self) -> Result<(), RunError> {
        let monitors = self.executor.monitors();
        self.samples.push(Sample {
            time: self.time,
            step: self.steps,
            dt: self.dt,
            monitors,
        });
        if monitors.finite() {
            Ok(())
        } else {
            Err(RunError::NonFinite {
                step: self.steps,
                time: self.time,
            })
        }
    }

    /// Step until the time reaches `end`, then read the monitors once more
    /// if the last step was not read, so the reads cover every step.
    ///
    /// # Errors
    /// [`RunError::NonFinite`] if a monitor read, or a re-estimate of the
    /// stable step, is not finite.
    pub fn run_until(&mut self, end: f64) -> Result<(), RunError> {
        loop {
            if self.time >= end {
                break;
            }
            self.step()?;
        }
        if self.samples.last().is_none_or(|s| s.step != self.steps) {
            self.read()?;
        }
        Ok(())
    }

    /// Start a measurement window: empty the sums, then add every step's
    /// displacements and contact forces to them until
    /// [`Stepper::close_window`].
    pub fn open_window(&mut self) {
        self.executor.clear_accumulators();
        self.window = true;
    }

    /// Stop adding to the window sums.
    pub const fn close_window(&mut self) {
        self.window = false;
    }

    /// The executor, to read.
    pub const fn executor(&self) -> &E {
        &self.executor
    }

    /// The executor, to snapshot or to change its pose track.
    pub const fn executor_mut(&mut self) -> &mut E {
        &mut self.executor
    }

    /// The executor, the loop given up: a run that goes on under another
    /// configuration, as a catch does after its settle, builds a new loop
    /// around it ([`Stepper::new`]).
    ///
    /// A coupled run's executor comes back on a track of one pose, the body's
    /// last, so the obstacle stays where the body came to. Left posed step by
    /// step it would keep the last step's two poses, and a loop without the
    /// coupling would replay that step's motion on every step. A one-pose
    /// track holds its pose at every time, so its interval is any positive.
    ///
    /// # Errors
    /// An [`ObstacleError`] if the coupled body's last pose is not a unit
    /// quaternion with a finite translation: the run had already broken.
    pub fn into_executor(mut self) -> Result<E, ObstacleError> {
        if let Some(coupling) = &self.coupling {
            self.executor
                .set_poses(self.time, 1.0, &[coupling.state.pose])?;
        }
        Ok(self.executor)
    }

    /// The step size in use.
    #[must_use]
    pub const fn dt(&self) -> f64 {
        self.dt
    }

    /// The current time.
    #[must_use]
    pub const fn time(&self) -> f64 {
        self.time
    }

    /// Steps taken.
    #[must_use]
    pub const fn steps(&self) -> u64 {
        self.steps
    }

    /// The stiffness quotient `vᵀKv / vᵀMv` of the vector that set the latest
    /// step: `ω_el²` for an elastic material, and for a viscous one the top
    /// vector of `M⁻¹(K + βC)`, which may sit well below the elastic top mode.
    #[must_use]
    pub const fn omega_squared(&self) -> f64 {
        self.omega_squared
    }

    /// The viscous damping quotient `vᵀCv / vᵀMv` of the vector that set the
    /// latest step.
    #[must_use]
    pub const fn damping_quotient(&self) -> f64 {
        self.damping_quotient
    }

    /// How many times the stable step has been estimated.
    #[must_use]
    pub const fn estimates(&self) -> u64 {
        self.estimates
    }

    /// The monitor reads so far.
    #[must_use]
    pub fn samples(&self) -> &[Sample] {
        &self.samples
    }

    /// The coupled body and its state now, if one is coupled.
    #[must_use]
    pub fn body(&self) -> Option<(&RigidBody, &BodyState)> {
        self.coupling.as_ref().map(|c| (&c.body, &c.state))
    }

    /// The coupled body's every step so far; empty without one.
    #[must_use]
    pub fn body_samples(&self) -> &[BodySample] {
        self.coupling.as_ref().map_or(&[], |c| &c.samples)
    }
}

/// The generic validity gates over a run's monitor reads (plan §15a as
/// amended, §16e). Each refuses to judge (`None`) when a read it covers is
/// not finite.
pub mod gates {
    use super::{Monitors, Sample};

    /// Kinetic over internal energy on an interval: the interval's mean
    /// kinetic energy over its mean internal energy.
    ///
    /// `None` if no read falls in `[from, to]`, a read there is not finite,
    /// or the internal energy there is zero. A ratio per read would be 0/0
    /// before first contact (plan §16e).
    #[must_use]
    pub fn kinetic_over_internal(samples: &[Sample], from: f64, to: f64) -> Option<f64> {
        let inside: Vec<&Sample> = samples
            .iter()
            .filter(|s| (from..=to).contains(&s.time))
            .collect();
        if inside.iter().any(|s| !s.monitors.finite()) {
            return None;
        }
        let (kinetic, internal) = inside.iter().fold((0.0, 0.0), |(k, i), s| {
            (
                k + s.monitors.kinetic_energy,
                i + s.monitors.internal_energy,
            )
        });
        (internal > 0.0).then(|| kinetic / internal)
    }

    /// The energy balance's largest error over the run, relative, for a run
    /// that starts with no energy: [`energy_balance_from`] a zero start.
    #[must_use]
    pub fn energy_balance(samples: &[Sample]) -> Option<f64> {
        energy_balance_from(&Monitors::default(), samples)
    }

    /// The energy balance's largest error over the run, relative, counted
    /// from `start`: the monitors read before the run's first step, such as
    /// just after `Executor::set_state`.
    ///
    /// At each read it is the change in `W_contact + W_gravity` from `start`,
    /// less the change in `U + K + D`, over the run's peak internal energy
    /// `U`. The works, the damping's loss and the kinetic energy are at the
    /// latest half step, so `U` is read there too
    /// (`Monitors::half_step_internal_energy`). Read at the step's end
    /// instead, it is off by `½ Δt |dU/dt|`, an error of first order in the
    /// step that an impact makes large.
    ///
    /// The start's internal energy is its `U`: before a step there is no
    /// step's force to take it to the half step. That is exact for a start at
    /// rest, such as a settled body. A start that moves while loaded is off by
    /// `½ Δt f · v`; a read after the run's first step, given as `start`,
    /// is not.
    ///
    /// `None` if a read is not finite, or before any internal energy.
    #[must_use]
    pub fn energy_balance_from(start: &Monitors, samples: &[Sample]) -> Option<f64> {
        if !start.finite() || samples.iter().any(|s| !s.monitors.finite()) {
            return None;
        }
        let stored = |m: &Monitors| m.half_step_internal_energy + m.kinetic_energy + m.damping_loss;
        let supplied = |m: &Monitors| m.contact_work + m.gravity_work;
        let at_start = stored(start) - supplied(start);
        let peak = samples
            .iter()
            .map(|s| s.monitors.internal_energy)
            .fold(start.internal_energy, f64::max);
        (peak > 0.0).then(|| {
            samples
                .iter()
                .map(|s| (stored(&s.monitors) - supplied(&s.monitors) - at_start).abs())
                .fold(0.0, f64::max)
                / peak
        })
    }

    /// Whether any element reached `J ≤ 0` (K4), from the last read, which
    /// [`super::Stepper::run_until`] takes after the last step.
    #[must_use]
    pub fn inverted(samples: &[Sample]) -> bool {
        samples
            .last()
            .is_some_and(|s| s.monitors.inverted_element_steps > 0)
    }
}
