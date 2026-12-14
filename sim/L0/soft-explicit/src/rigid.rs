//! A free rigid body coupled to the soft body through the obstacle
//! (`docs/SOFT_ROCKET_CATCH_PLAN.md` §6): the rocket catch's booster.
//!
//! The body is the obstacle. Its pose is known at whole steps, and its
//! velocity and angular momentum at half steps, as the nodes' are. A step
//! from `t` to `t + Δt`, given the force `F` and moment `M` on the body over
//! it, about its centre of mass:
//!
//! - **the kick**: `v += Δt (g + F / m)` and `L += Δt M`;
//! - **the drift**: `x += Δt v`, and the orientation follows the body's
//!   torque-free motion with angular momentum `L` for `Δt`.
//!
//! The body is symmetric about its body `z` axis, with inertia `I_t` about
//! every transverse axis through its centre of mass and `I_a` about its own.
//! Its torque-free motion is then exact in closed form: with `e₃` its axis in
//! the world frame, `ω = L / I_t + σ e₃` with `σ = (L · e₃)(1/I_a − 1/I_t)`
//! constant, and the rotation after a time `τ` is a turn by `τ |L| / I_t`
//! about `L`, on the world side, and by `τ σ` about the body's own axis. The
//! two commute. So a free body precesses exactly at every step, whatever the
//! step, and a body under a moment is integrated by the kick–drift splitting
//! the nodes' central difference is, second order in the step.
//!
//! It runs at f64 on the host. The poses it gives an executor are a function
//! of the contact totals alone, so executors that are bit for bit on those
//! stay bit for bit coupled.
//!
//! # The prediction
//!
//! The soft body meets the body where it is predicted to end the step, and the
//! body then moves by the force that took (plan §6a). Predicted from the last
//! step's force alone, a body under about four times the mass or the turning
//! inertia of the nodes it holds chatters: the nodes, put where the body was
//! to be, push it somewhere else, and the error grows each step (R3).
//! [`RigidBody::held_prediction`] predicts the body moving with the nodes it
//! holds instead, from their added mass at the step's end
//! ([`HeldMass`]). The force the body gets is still the contact's, so
//! momentum is kept to rounding as before.

use crate::executor::HeldMass;
use crate::f64::{Pose, vec3_add, vec3_cross, vec3_dot, vec3_length, vec3_scale, vec3_sub};

/// A rigid body symmetric about its body `z` axis: its mass, its inertia
/// about its centre of mass, and the gravity it falls under.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidBody {
    mass: f64,
    transverse_inertia: f64,
    axial_inertia: f64,
    gravity: [f64; 3],
}

/// A rigid body's state: its pose at a whole step, its velocity and angular
/// momentum over the step before (at the half step), as the nodes' are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    /// Body to world. The body frame's origin is the centre of mass, and its
    /// `z` axis the body's axis of symmetry.
    pub pose: Pose,
    /// The centre of mass's velocity, world frame.
    pub velocity: [f64; 3],
    /// The angular momentum about the centre of mass, world frame.
    pub angular_momentum: [f64; 3],
}

/// Why a [`RigidBody`] was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum BodyError {
    /// A mass or an inertia is not positive and finite.
    #[error("the body's mass and inertias must be positive and finite")]
    Mass,
    /// The gravity is not finite.
    #[error("the body's gravity must be finite")]
    Gravity,
}

/// One step of a coupled body, as [`crate::stepping::Stepper`] records it
/// every step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodySample {
    /// The time at the step's end.
    pub time: f64,
    /// Steps taken so far.
    pub step: u64,
    /// The step's size.
    pub dt: f64,
    /// The state after the step: the pose at its end, the velocity and
    /// angular momentum over it.
    pub state: BodyState,
    /// The pose the soft body met at the step's end: the prediction from
    /// the step before's force (plan §6a). The body ends at `state.pose`.
    pub predicted: Pose,
    /// The pocket's force on the body over the step: the negative of the
    /// contact resultant on the nodes.
    pub force: [f64; 3],
    /// The pocket's moment on the body about its centre of mass as posed at
    /// the step's start: the negative of the contact moment on the nodes.
    pub moment: [f64; 3],
    /// The sum of the nodes' contact normal-force magnitudes over the step.
    pub normal_force: f64,
    /// The centre of mass's acceleration over the step, `g + F / m`.
    pub acceleration: [f64; 3],
}

impl RigidBody {
    /// A body of `mass`, with inertia `transverse_inertia` about every axis
    /// through its centre of mass across its own, and `axial_inertia` about
    /// its own, falling under `gravity`.
    ///
    /// # Errors
    /// [`BodyError::Mass`] unless the mass and inertias are positive and
    /// finite; [`BodyError::Gravity`] unless the gravity is finite.
    pub fn new(
        mass: f64,
        transverse_inertia: f64,
        axial_inertia: f64,
        gravity: [f64; 3],
    ) -> Result<Self, BodyError> {
        if ![mass, transverse_inertia, axial_inertia]
            .iter()
            .all(|&x| x.is_finite() && x > 0.0)
        {
            return Err(BodyError::Mass);
        }
        if !gravity.iter().all(|g| g.is_finite()) {
            return Err(BodyError::Gravity);
        }
        Ok(Self {
            mass,
            transverse_inertia,
            axial_inertia,
            gravity,
        })
    }

    /// The mass.
    #[must_use]
    pub const fn mass(&self) -> f64 {
        self.mass
    }

    /// The inertia about a transverse axis through the centre of mass.
    #[must_use]
    pub const fn transverse_inertia(&self) -> f64 {
        self.transverse_inertia
    }

    /// The inertia about the body's own axis.
    #[must_use]
    pub const fn axial_inertia(&self) -> f64 {
        self.axial_inertia
    }

    /// The gravity the body falls under.
    #[must_use]
    pub const fn gravity(&self) -> [f64; 3] {
        self.gravity
    }

    /// The state to start a run from, for a body at `pose` moving at
    /// `velocity` with `angular_momentum` at the start, and no contact on it:
    /// its velocity backed off to the half step before by gravity alone,
    /// `v − ½ Δt g`, with `dt` the run's first step. A free fall started so
    /// lies on its exact parabola at every step.
    #[must_use]
    pub fn start_state(
        &self,
        pose: Pose,
        velocity: [f64; 3],
        angular_momentum: [f64; 3],
        dt: f64,
    ) -> BodyState {
        BodyState {
            pose,
            velocity: vec3_sub(velocity, vec3_scale(self.gravity, 0.5 * dt)),
            angular_momentum,
        }
    }

    /// The angular velocity of a body posed at `pose` with angular momentum
    /// `angular_momentum`, world frame: `L / I_t + σ e₃`.
    #[must_use]
    pub fn angular_velocity(&self, pose: Pose, angular_momentum: [f64; 3]) -> [f64; 3] {
        let axis = crate::f64::pose_rotate(pose, [0.0, 0.0, 1.0]);
        vec3_add(
            vec3_scale(angular_momentum, 1.0 / self.transverse_inertia),
            vec3_scale(axis, self.spin(axis, angular_momentum)),
        )
    }

    /// `σ = (L · e₃)(1/I_a − 1/I_t)`: the rate the body turns about its own
    /// axis beyond `L / I_t`.
    fn spin(&self, axis: [f64; 3], angular_momentum: [f64; 3]) -> f64 {
        vec3_dot(angular_momentum, axis)
            * (1.0 / self.axial_inertia - 1.0 / self.transverse_inertia)
    }

    /// The centre of mass's acceleration under `force`: `g + F / m`.
    #[must_use]
    pub fn acceleration(&self, force: [f64; 3]) -> [f64; 3] {
        vec3_add(self.gravity, vec3_scale(force, 1.0 / self.mass))
    }

    /// The state a step `dt` after `state`, with `force` on the body and
    /// `moment` about its centre of mass over the step: the kick, then the
    /// drift.
    #[must_use]
    pub fn step(&self, state: &BodyState, force: [f64; 3], moment: [f64; 3], dt: f64) -> BodyState {
        let velocity = vec3_add(state.velocity, vec3_scale(self.acceleration(force), dt));
        let angular_momentum = vec3_add(state.angular_momentum, vec3_scale(moment, dt));
        let pose = self.drift(state.pose, velocity, angular_momentum, dt);
        BodyState {
            pose,
            velocity,
            angular_momentum,
        }
    }

    /// The pose `dt` after `pose`, moving at `velocity` with angular momentum
    /// `angular_momentum`, free of any force: the centre of mass moved by
    /// `dt v`, the rotation turned by the exact torque-free motion,
    /// renormalized.
    #[must_use]
    pub fn drift(
        &self,
        pose: Pose,
        velocity: [f64; 3],
        angular_momentum: [f64; 3],
        dt: f64,
    ) -> Pose {
        let axis = crate::f64::pose_rotate(pose, [0.0, 0.0, 1.0]);
        let about_momentum = turn(vec3_scale(angular_momentum, dt / self.transverse_inertia));
        let about_axis = turn([0.0, 0.0, dt * self.spin(axis, angular_momentum)]);
        let q = multiply(
            multiply(about_momentum, [pose.qw, pose.qx, pose.qy, pose.qz]),
            about_axis,
        );
        let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        let moved = vec3_add([pose.tx, pose.ty, pose.tz], vec3_scale(velocity, dt));
        Pose {
            qw: q[0] / norm,
            qx: q[1] / norm,
            qy: q[2] / norm,
            qz: q[3] / norm,
            tx: moved[0],
            ty: moved[1],
            tz: moved[2],
        }
    }

    /// The pose the body ends a step at, moving with the nodes it holds
    /// (plan §6a, R3).
    ///
    /// `free` is the body's pose a step on with no contact on it
    /// ([`RigidBody::step`] with no force or moment), and `held` the added
    /// mass of the nodes it holds there. Moved `δ = (Δp, φ)` from `free`, the
    /// body meets from them the wrench `(gap + M_c δ) / Δt²`, which moves it
    /// by `δ` when
    ///
    /// `(𝕄 + M_c) δ = −gap`,
    ///
    /// with `𝕄` its own mass and its inertia as posed at `free`. That is the
    /// body and the nodes moving as one over the step, by their momenta and
    /// the nodes' forces this step: their centre of mass. The result is
    /// `free` moved by `δ`, turned on the world side; `free` itself where
    /// nothing is held.
    // Nothing held at all: the free pose itself, to the bit.
    #[allow(clippy::float_cmp)]
    #[must_use]
    pub fn held_prediction(&self, free: Pose, held: &HeldMass) -> Pose {
        if held.gap == [0.0; 6] {
            return free;
        }
        let mut system = held.matrix();
        let axis = crate::f64::pose_rotate(free, [0.0, 0.0, 1.0]);
        for row in 0..3 {
            system[row][row] += self.mass;
            for column in 0..3 {
                let identity = if row == column { 1.0 } else { 0.0 };
                system[3 + row][3 + column] += self.transverse_inertia * identity
                    + (self.axial_inertia - self.transverse_inertia) * axis[row] * axis[column];
            }
        }
        let delta = solve(&system, held.gap.map(|g| -g));
        let q = multiply(
            turn([delta[3], delta[4], delta[5]]),
            [free.qw, free.qx, free.qy, free.qz],
        );
        let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        Pose {
            qw: q[0] / norm,
            qx: q[1] / norm,
            qy: q[2] / norm,
            qz: q[3] / norm,
            tx: free.tx + delta[0],
            ty: free.ty + delta[1],
            tz: free.tz + delta[2],
        }
    }

    /// The kinetic energy at the half step: `½ m v² + ½ L · ω`. Its
    /// rotational part is constant over a drift, so the pose's end does not
    /// matter.
    #[must_use]
    pub fn kinetic_energy(&self, state: &BodyState) -> f64 {
        let omega = self.angular_velocity(state.pose, state.angular_momentum);
        0.5 * self.mass * vec3_dot(state.velocity, state.velocity)
            + 0.5 * vec3_dot(state.angular_momentum, omega)
    }

    /// The potential energy in gravity at the half step, where the kinetic
    /// energy is: `−m g · (x − ½ Δt v)`, with `dt` the step `state`'s
    /// velocity spans. Read there, the kinetic and potential energies of a
    /// free fall sum to a constant at every step, to rounding.
    #[must_use]
    pub fn potential_energy(&self, state: &BodyState, dt: f64) -> f64 {
        let at = vec3_sub(
            [state.pose.tx, state.pose.ty, state.pose.tz],
            vec3_scale(state.velocity, 0.5 * dt),
        );
        -self.mass * vec3_dot(self.gravity, at)
    }

    /// The momentum, `m v`, at the half step.
    #[must_use]
    pub const fn momentum(&self, state: &BodyState) -> [f64; 3] {
        vec3_scale(state.velocity, self.mass)
    }

    /// The angular momentum about the world origin at the half step:
    /// `L + x × m v`, with `x` the centre of mass at the step's end (the
    /// same as at its start: the step moved it along `v`).
    #[must_use]
    pub const fn world_angular_momentum(&self, state: &BodyState) -> [f64; 3] {
        let at = [state.pose.tx, state.pose.ty, state.pose.tz];
        vec3_add(state.angular_momentum, vec3_cross(at, self.momentum(state)))
    }
}

/// `matrix x = rhs` for a symmetric positive-definite `matrix`, by
/// Cholesky's factorization. The body's own mass makes every [`HeldMass`]
/// system so.
// The factorization and the two substitutions, written as their sums.
#[allow(clippy::needless_range_loop)]
fn solve(matrix: &[[f64; 6]; 6], rhs: [f64; 6]) -> [f64; 6] {
    let mut lower = [[0.0; 6]; 6];
    for row in 0..6 {
        for column in 0..=row {
            let mut sum = matrix[row][column];
            for k in 0..column {
                sum -= lower[row][k] * lower[column][k];
            }
            lower[row][column] = if row == column {
                sum.sqrt()
            } else {
                sum / lower[column][column]
            };
        }
    }
    let mut forward = [0.0; 6];
    for row in 0..6 {
        let mut sum = rhs[row];
        for k in 0..row {
            sum -= lower[row][k] * forward[k];
        }
        forward[row] = sum / lower[row][row];
    }
    let mut solution = [0.0; 6];
    for row in (0..6).rev() {
        let mut sum = forward[row];
        for k in row + 1..6 {
            sum -= lower[k][row] * solution[k];
        }
        solution[row] = sum / lower[row][row];
    }
    solution
}

/// The unit quaternion of a turn by the rotation vector `r`: by `|r|` about
/// `r`'s direction, `(cos ½|r|, r sin(½|r|) / |r|)`.
fn turn(r: [f64; 3]) -> [f64; 4] {
    let angle = vec3_length(r);
    let half = 0.5 * angle;
    // `sin(½θ)/θ` tends to ½; at zero the vector part is zero either way.
    let scale = if angle > 0.0 { half.sin() / angle } else { 0.5 };
    [half.cos(), r[0] * scale, r[1] * scale, r[2] * scale]
}

/// The quaternion product `a b`: the turn `b`, then `a`.
fn multiply(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let (wa, va) = (a[0], [a[1], a[2], a[3]]);
    let (wb, vb) = (b[0], [b[1], b[2], b[3]]);
    let v = vec3_add(
        vec3_add(vec3_scale(vb, wa), vec3_scale(va, wb)),
        vec3_cross(va, vb),
    );
    [wa * wb - vec3_dot(va, vb), v[0], v[1], v[2]]
}
