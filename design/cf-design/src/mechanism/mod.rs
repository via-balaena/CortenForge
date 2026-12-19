//! Mechanism assembly types.
//!
//! A mechanism is a multi-part assembly connected by joints — the atomic unit
//! of design in cf-design. Build one using [`Mechanism::builder`]:
//!
//! - [`Mechanism`] — validated assembly with tendon channels applied
//! - [`MechanismBuilder`] — chainable builder for constructing mechanisms
//! - [`Part`] — named solid body with material and flex zones
//! - [`Material`] / [`ManufacturingProcess`] — physical properties
//! - [`JointDef`] / [`JointKind`] — joint connections between parts
//! - [`TendonDef`] / [`TendonWaypoint`] — tendon routing and channel subtraction
//! - [`ActuatorDef`] / [`ActuatorKind`] / [`ActuatorTarget`] — tendon and joint actuation
//! - [`PrintProfile`] — manufacturing clearance constraints
//! - [`MechanismError`] — structural validation error
//! - [`DesignWarning`] — manufacturing validation diagnostic
//! - [`FlexZone`] / [`Plane`] — compliant mechanism support

pub mod actuator;
mod analytical_shape;
pub mod builder;
pub mod bushing;
pub mod flex_split;
pub mod joint;
pub mod linkage;
pub mod mass;
pub mod material;
mod mjcf;
mod model_builder;
pub mod part;
pub mod print;
mod shapes;
mod stl;
pub mod templates;
pub mod tendon;
pub mod units;
pub mod validate;

pub use actuator::{ActuatorDef, ActuatorKind, ActuatorTarget};
pub use analytical_shape::AnalyticalShape;
pub use builder::{Mechanism, MechanismBuilder, MechanismError};
pub use bushing::{Bushing, shear_modulus_from_shore_a};
pub use flex_split::{CrossSection, FlexJoint, SplitResult, measure_cross_section, split_part};
pub use joint::{JointDef, JointKind};
pub use linkage::{LinkageDef, LinkageKind};
pub use mass::MassProperties;
pub use material::{ManufacturingProcess, Material};
pub use part::{FlexZone, Part, Plane};
pub use print::PrintProfile;
pub use shapes::ShapeMode;
pub use tendon::{TendonDef, TendonWaypoint};
pub use validate::DesignWarning;
