//! The coupling's fixtures (`docs/SOFT_ROCKET_CATCH_PLAN.md` §7, R2): a free
//! body with a flat base, striking a free-floating block, and bouncing on a
//! confined pad.
//!
//! The body's distance field is a half-space: in its body frame the base is
//! the plane `z = base`, and the body fills `z > base`. A linear field is
//! exact in the tricubic lookup, so the base is flat to rounding wherever the
//! grid reaches; below the grid the clamped lookup reads its bottom face, a
//! positive distance, so a node far under the base is outside.

use crate::executor::{Executor, Obstacle, ObstacleError};
use crate::f64::{Material, Pose};
use crate::fixtures::conformance::{self, SILICONE};
use crate::fixtures::grid::{BakeError, bake};
use crate::rigid::{BodyError, RigidBody};
use crate::stepping::{Stepper, StepperConfig};
use crate::{ExplicitModel, ModelError};

/// Why a coupled fixture could not be built.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum FixtureError {
    /// Its model was rejected.
    #[error(transparent)]
    Model(#[from] ModelError),
    /// Its body's field could not be baked.
    #[error(transparent)]
    Bake(#[from] BakeError),
    /// Its body was rejected.
    #[error(transparent)]
    Body(#[from] BodyError),
}

/// A soft body, a free body as its obstacle, and how the free body starts.
#[derive(Clone, Debug)]
pub struct Coupled {
    /// The soft body.
    pub model: ExplicitModel,
    /// The free body's distance field and friction. Its pose track holds the
    /// body's starting pose; a coupled run poses it step by step.
    pub obstacle: Obstacle,
    /// The free body.
    pub body: RigidBody,
    /// The free body's pose at the start.
    pub pose: Pose,
    /// Its velocity at the start.
    pub velocity: [f64; 3],
    /// Its angular momentum about its centre of mass at the start.
    pub angular_momentum: [f64; 3],
    /// The run's mass damping.
    pub damping: f64,
}

impl Coupled {
    /// A run over `executor` from time 0, the body coupled, starting with no
    /// contact on it ([`RigidBody::start_state`]).
    ///
    /// # Errors
    /// The [`ObstacleError`] [`Stepper::couple`] refuses the body with.
    pub fn stepper<E: Executor>(&self, executor: E) -> Result<Stepper<E>, ObstacleError> {
        self.stepper_with(executor, StepperConfig::new(self.damping))
    }

    /// [`Coupled::stepper`] with `config` in place of the plan's values.
    ///
    /// # Errors
    /// The [`ObstacleError`] [`Stepper::couple`] refuses the body with.
    pub fn stepper_with<E: Executor>(
        &self,
        executor: E,
        config: StepperConfig,
    ) -> Result<Stepper<E>, ObstacleError> {
        let mut stepper = Stepper::new(executor, config, 0.0);
        let state = self.body.start_state(
            self.pose,
            self.velocity,
            self.angular_momentum,
            stepper.dt(),
        );
        stepper.couple(self.body, state)?;
        Ok(stepper)
    }
}

/// A flat base at `z = base` in the body frame, the body filling `z > base`,
/// baked at `cell` over `x, y ∈ [−reach, reach]` and `z ∈ base ± depth`,
/// at `pose`.
///
/// # Errors
/// A [`BakeError`] unless `reach` and `depth` are whole numbers of cells.
pub fn flat_base(
    base: f64,
    (reach, depth, cell): (f64, f64, f64),
    pose: Pose,
    friction: f64,
) -> Result<Obstacle, BakeError> {
    let (grid, values) = bake(
        [-reach, -reach, base - depth],
        [reach, reach, base + depth],
        cell,
        |p| base - p[2],
    )?;
    Ok(Obstacle {
        grid,
        values,
        fine: None,
        start: 0.0,
        interval: 1.0,
        poses: vec![pose],
        friction,
    })
}

/// The striking body's mass: twice the block's, so the two share the
/// momentum.
pub const STRIKE_MASS: f64 = 0.04;

/// How far the striking body's centre of mass is above its base.
pub const STRIKE_BASE: f64 = 0.03;

/// The momentum gate's fixture (R2): a body strikes a free-floating block.
///
/// The body is twice the block's mass, with a flat base wider than the
/// block, which is 3 × 3 × 2 cubes of 10 mm. It strikes off the block's
/// centre, moving across it as it falls, and turning. No gravity, no damping,
/// nothing held; friction 0.5, so the strike pushes the block sideways and
/// turns it as well as down.
///
/// # Errors
/// A [`FixtureError`] if its model, field or body is rejected.
pub fn strike() -> Result<Coupled, FixtureError> {
    let model = conformance::block_model((3, 3, 2), |_| SILICONE, |_| false)?;
    let pose = Pose {
        tx: 0.02,
        ty: 0.012,
        tz: 0.02 + 0.0002 + STRIKE_BASE,
        ..conformance::IDENTITY
    };
    // A cylinder 30 mm in radius and 100 mm long.
    let (radius, length) = (0.03_f64, 0.1_f64);
    let transverse = STRIKE_MASS * (3.0 * radius * radius + length * length) / 12.0;
    let axial = STRIKE_MASS * radius * radius / 2.0;
    Ok(Coupled {
        model,
        obstacle: flat_base(-STRIKE_BASE, (0.04, 0.01, 0.002), pose, 0.5)?,
        body: RigidBody::new(STRIKE_MASS, transverse, axial, [0.0; 3])?,
        pose,
        velocity: [0.04, -0.03, -0.25],
        angular_momentum: [2.0e-5, -1.0e-5, 1.8e-5],
        damping: 0.0,
    })
}

/// The bounce's pad: the catch's liner material (plan §4a), elastic: μ of
/// 3 × 10⁵ Pa, ν of 0.49 and ρ of 1100 kg/m³.
pub const PAD: Material = Material {
    mu: 0.3e6,
    lambda: 0.3e6 * 2.0 * 0.49 / (1.0 - 2.0 * 0.49),
    c2: 0.0,
    viscosity: 0.0,
    density: 1100.0,
};

/// The pad's cube: it is 2 × 2 × 8 of them.
pub const PAD_CELL: f64 = 0.05;

/// The pad's height.
pub const PAD_HEIGHT: f64 = 8.0 * PAD_CELL;

/// The pad's cross-section.
pub const PAD_AREA: f64 = 4.0 * PAD_CELL * PAD_CELL;

/// The booster's figures (plan §3): its mass, its inertias, and how far its
/// centre of mass is above its base.
pub const BOOSTER_MASS: f64 = 25_000.0;
/// The booster's inertia about a transverse axis through its centre of mass.
pub const BOOSTER_TRANSVERSE_INERTIA: f64 = 3.0e6;
/// The booster's inertia about its axis.
pub const BOOSTER_AXIAL_INERTIA: f64 = 6.0e4;
/// How far the booster's centre of mass is above its base.
pub const BOOSTER_BASE: f64 = 12.0;

/// The speed the booster meets the pad at: a peak strain of about 0.5 %.
pub const BOUNCE_SPEED: f64 = 0.008;

/// The bounce's fixture (R2): the booster falls on a confined pad.
///
/// Its base is flat and wider than the pad, which is of the liner, 0.1 m
/// square and 0.4 m tall: 4.4 kg against its 25 t. The pad's foot is held and every node moves only along
/// z, as between frictionless walls: uniaxial strain, a spring of stiffness
/// `(λ + 2μ) A / h`. No gravity, no damping, no friction. The base starts
/// 0.5 mm above the pad, centred on it.
///
/// # Errors
/// A [`FixtureError`] if its model, field or body is rejected.
pub fn bounce() -> Result<Coupled, FixtureError> {
    let (positions, elements) = conformance::block((2, 2, 8), PAD_CELL);
    let held = positions.iter().map(|p| p[2] == 0.0).collect();
    let nodes = positions.len();
    let count = elements.len();
    let model = ExplicitModel::new(positions, elements, vec![PAD; count], held)?
        .with_constraints(vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]; nodes])?;
    let pose = Pose {
        tx: PAD_CELL,
        ty: PAD_CELL,
        tz: PAD_HEIGHT + 0.0005 + BOOSTER_BASE,
        ..conformance::IDENTITY
    };
    Ok(Coupled {
        model,
        obstacle: flat_base(-BOOSTER_BASE, (0.2, 0.05, 0.05), pose, 0.0)?,
        body: RigidBody::new(
            BOOSTER_MASS,
            BOOSTER_TRANSVERSE_INERTIA,
            BOOSTER_AXIAL_INERTIA,
            [0.0; 3],
        )?,
        pose,
        velocity: [0.0, 0.0, -BOUNCE_SPEED],
        angular_momentum: [0.0; 3],
        damping: 0.0,
    })
}
