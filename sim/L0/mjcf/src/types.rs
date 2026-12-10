//! Intermediate representation types for MJCF data.
//!
//! These types represent the parsed MJCF structure before conversion to sim types.
//! They closely mirror the MJCF XML schema but use Rust-native types.

use nalgebra::{Matrix3, Point3, UnitQuaternion, Vector3, Vector4};
use sim_core::FlexBendingType;

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

// ============================================================================
// Attribute values
// ============================================================================

/// The first values of an attribute that holds `N`, as written.
///
/// MuJoCo 3.5.0 reads these attributes (`friction`, `solref`, `gear`, ...) with
/// `exact = false` (`xml_util.cc` `ReadAttr`): a document may give the first
/// `k` of the `N` values, and the others keep the value of the element's
/// default class, else MuJoCo's default. So `friction="0.7"` on a geom is
/// `[0.7, 0.005, 0.0001]`, and `[0.7, 0.1, 0.2]` under a class with
/// `friction="1 0.1 0.2"`.
#[derive(Debug, Clone, Copy)]
pub struct Prefix<const N: usize> {
    values: [f64; N],
    len: usize,
}

impl<const N: usize> Prefix<N> {
    /// The values given; `None` when there are none or more than `N`.
    #[must_use]
    pub fn new(given: &[f64]) -> Option<Self> {
        if given.is_empty() || given.len() > N {
            return None;
        }
        let mut values = [0.0; N];
        values[..given.len()].copy_from_slice(given);
        Some(Self {
            values,
            len: given.len(),
        })
    }

    /// All `N` values, as given.
    #[must_use]
    pub fn full(values: [f64; N]) -> Self {
        Self { values, len: N }
    }

    /// The values given, from 1 to `N` of them.
    #[must_use]
    pub fn given(&self) -> &[f64] {
        &self.values[..self.len]
    }

    /// `base` with its first values replaced by the given ones.
    #[must_use]
    pub fn over(&self, base: [f64; N]) -> [f64; N] {
        let mut out = base;
        out[..self.len].copy_from_slice(self.given());
        out
    }

    /// The given values followed by those of `base` past them: how a class's
    /// values reach an element, or a parent class's reach its child.
    #[must_use]
    pub fn over_prefix(&self, base: &Self) -> Self {
        let len = self.len.max(base.len);
        let mut values = [0.0; N];
        values[..len].copy_from_slice(&base.values[..len]);
        values[..self.len].copy_from_slice(self.given());
        Self { values, len }
    }
}

impl<const N: usize> PartialEq for Prefix<N> {
    fn eq(&self, other: &Self) -> bool {
        self.given() == other.given()
    }
}

#[cfg(feature = "serde")]
impl<const N: usize> Serialize for Prefix<N> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.given().serialize(serializer)
    }
}

#[cfg(feature = "serde")]
impl<'de, const N: usize> Deserialize<'de> for Prefix<N> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let given = Vec::<f64>::deserialize(deserializer)?;
        Self::new(&given).ok_or_else(|| {
            serde::de::Error::custom(format!("expected 1 to {N} values, found {}", given.len()))
        })
    }
}

/// MuJoCo's `false | true | auto` keyword (`TFAuto_map`,
/// `xml_native_reader.cc`), for a `limited`-style attribute.
///
/// `Auto`, as an unwritten one, limits when the range increases, and under
/// `<compiler autolimits="false"/>` a range other than `0 0` beside it is
/// refused (`builder/limits.rs`, MuJoCo's `islimited` and `checklimited`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum TfAuto {
    /// `false`.
    False,
    /// `true`.
    True,
    /// `auto`.
    Auto,
}

impl TfAuto {
    /// The value a keyword names, exactly as written.
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "false" => Some(Self::False),
            "true" => Some(Self::True),
            "auto" => Some(Self::Auto),
            _ => None,
        }
    }
}

// ============================================================================
// Global Options
// ============================================================================

/// Integration method for simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfIntegrator {
    /// Explicit Euler integration (first-order).
    #[default]
    Euler,
    /// 4th-order Runge-Kutta (high accuracy, expensive).
    RK4,
    /// Full implicit integration (asymmetric D, LU factorization).
    Implicit,
    /// Implicit-fast (skips Coriolis terms).
    ImplicitFast,
    /// Legacy diagonal-only implicit for per-DOF spring/damper forces.
    ImplicitSpringDamper,
}

impl MjcfIntegrator {
    /// The integrator a keyword names, exactly as written: MuJoCo's
    /// `integrator_map` (`xml_native_reader.cc`) and `implicitspringdamper`, an
    /// extension.
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "Euler" => Some(Self::Euler),
            "RK4" => Some(Self::RK4),
            "implicit" => Some(Self::Implicit),
            "implicitfast" => Some(Self::ImplicitFast),
            "implicitspringdamper" => Some(Self::ImplicitSpringDamper),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Euler => "Euler",
            Self::RK4 => "RK4",
            Self::Implicit => "implicit",
            Self::ImplicitFast => "implicitfast",
            Self::ImplicitSpringDamper => "implicitspringdamper",
        }
    }
}

/// Friction cone type for contact constraints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfConeType {
    /// Pyramidal approximation to friction cone (faster).
    #[default]
    Pyramidal,
    /// Elliptic friction cone (more accurate).
    Elliptic,
}

impl MjcfConeType {
    /// The cone a keyword names, exactly as written (MuJoCo's `cone_map`).
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "pyramidal" => Some(Self::Pyramidal),
            "elliptic" => Some(Self::Elliptic),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Pyramidal => "pyramidal",
            Self::Elliptic => "elliptic",
        }
    }
}

/// Constraint solver algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfSolverType {
    /// Projected Gauss-Seidel (PGS) solver.
    PGS,
    /// Conjugate Gradient solver.
    CG,
    /// Newton solver (default, most accurate).
    #[default]
    Newton,
}

impl MjcfSolverType {
    /// The solver a keyword names, exactly as written (MuJoCo's `solver_map`).
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "PGS" => Some(Self::PGS),
            "CG" => Some(Self::CG),
            "Newton" => Some(Self::Newton),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::PGS => "PGS",
            Self::CG => "CG",
            Self::Newton => "Newton",
        }
    }
}

/// Jacobian computation type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfJacobianType {
    /// Dense Jacobian matrix.
    Dense,
    /// Sparse Jacobian matrix (better for large systems).
    Sparse,
    /// Sparse from 60 dofs, MuJoCo's default (`mj_isSparse`).
    #[default]
    Auto,
}

impl MjcfJacobianType {
    /// The Jacobian type a keyword names, exactly as written (MuJoCo's
    /// `jac_map`).
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "dense" => Some(Self::Dense),
            "sparse" => Some(Self::Sparse),
            "auto" => Some(Self::Auto),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Dense => "dense",
            Self::Sparse => "sparse",
            Self::Auto => "auto",
        }
    }
}

/// Simulation flags from `<flag>` element.
///
/// These control which features are enabled during simulation.
/// Note: This struct intentionally has many boolean fields to match MuJoCo's flag element.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
// Mirrors MuJoCo's `<flag>` element 1:1; field count is fixed by upstream
// schema, not a Rust modeling choice.
#[allow(clippy::struct_excessive_bools)]
pub struct MjcfFlag {
    /// Enable constraint force computation.
    pub constraint: bool,
    /// Enable equality constraints.
    pub equality: bool,
    /// Joint/tendon friction loss constraints.
    pub frictionloss: bool,
    /// Enable joint/tendon limit constraints.
    pub limit: bool,
    /// Enable contact force computation.
    pub contact: bool,
    /// Enable passive spring forces.
    pub spring: bool,
    /// Enable passive damping forces.
    pub damper: bool,
    /// Enable gravity force.
    pub gravity: bool,
    /// Clamping ctrl values to ctrlrange.
    pub clampctrl: bool,
    /// Enable warm-starting of constraint solver.
    pub warmstart: bool,
    /// Parent-child body collision filtering.
    pub filterparent: bool,
    /// Enable actuation.
    pub actuation: bool,
    /// Solref time constant safety floor (solref\[0\] >= 2*timestep).
    pub refsafe: bool,
    /// Enable sensor computation.
    pub sensor: bool,
    /// Enable mid-phase collision detection (BVH).
    pub midphase: bool,
    /// Native CCD (vs libccd fallback for convex collision).
    pub nativeccd: bool,
    /// Implicit damping in Euler integrator.
    pub eulerdamp: bool,
    /// Enable auto-reset on NaN/divergence.
    pub autoreset: bool,
    /// Enable contact parameter override.
    pub override_contacts: bool,
    /// Enable energy computation.
    pub energy: bool,
    /// Enable forward/inverse comparison stats.
    pub fwdinv: bool,
    /// Discrete-time inverse dynamics.
    pub invdiscrete: bool,
    /// Island discovery for parallel constraint solving.
    pub island: bool,
    /// Multi-point CCD for flat surfaces.
    pub multiccd: bool,
    /// Enable sleep/deactivation (MuJoCo sleep flag).
    pub sleep: bool,
}

impl Default for MjcfFlag {
    fn default() -> Self {
        Self {
            // Disable flags: true = feature enabled (bit NOT set in disableflags).
            constraint: true,
            equality: true,
            frictionloss: true,
            limit: true,
            contact: true,
            spring: true,
            damper: true,
            gravity: true,
            clampctrl: true,
            warmstart: true,
            filterparent: true,
            actuation: true,
            refsafe: true,
            sensor: true,
            midphase: true,
            nativeccd: true,
            eulerdamp: true,
            autoreset: true,
            island: true, // Fixed: was false, but MuJoCo defaults to disableflags=0 (S2e)
            // Enable flags: false = feature disabled (bit NOT set in enableflags).
            override_contacts: false,
            energy: false, // MuJoCo default: enableflags=0 (energy off unless explicit)
            fwdinv: false,
            invdiscrete: false,
            multiccd: false,
            sleep: false,
        }
    }
}

// ============================================================================
// Compiler Settings
// ============================================================================

/// Angular unit for MJCF compiler.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum AngleUnit {
    /// Angles specified in degrees (MuJoCo default).
    #[default]
    Degree,
    /// Angles specified in radians.
    Radian,
}

/// Mesh inertia computation mode from `<mesh inertia="..."/>`.
///
/// MuJoCo ref: `mjtMeshInertia` in `mjspec.h`.
/// Ordinals match MuJoCo: Convex=0, Exact=1, Legacy=2, Shell=3.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MeshInertia {
    /// Compute exact (volumetric) inertia on the convex hull.
    Convex,
    /// Compute exact (volumetric) inertia on the original mesh.
    /// Requires watertight, outward-oriented mesh.
    Exact,
    /// Legacy algorithm: each pyramid's volume taken positive. MuJoCo 3.5.0's
    /// default (`mjs_defaultMesh`, `user_init.c:242`).
    Legacy,
    /// Surface-area-weighted shell inertia. mass = density × total_area.
    Shell,
}

impl Default for MeshInertia {
    fn default() -> Self {
        Self::Legacy
    }
}

/// Inertia computation control from `<compiler inertiafromgeom="..."/>`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum InertiaFromGeom {
    /// Never compute inertia from geoms.
    False,
    /// Always compute inertia from geoms, overriding explicit `<inertial>`.
    True,
    /// Compute from geoms only when body lacks explicit `<inertial>` child.
    #[default]
    Auto,
}

/// Compiler settings from `<compiler>` element.
///
/// Controls how the MJCF model is compiled into simulation data.
/// All attributes use MuJoCo defaults.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
// Mirrors MuJoCo's `<compiler>` element 1:1; field count is fixed by
// upstream schema.
#[allow(clippy::struct_excessive_bools)]
pub struct MjcfCompiler {
    /// Angular unit for all angle-valued attributes.
    pub angle: AngleUnit,
    /// Euler angle rotation sequence: 3 bytes, each of `x`, `y`, `z`, `X`,
    /// `Y`, `Z` where an euler is resolved (MuJoCo's reader checks only the
    /// length).
    pub eulerseq: String,
    /// Directory for mesh and hfield files.
    pub meshdir: Option<String>,
    /// Directory for texture files.
    pub texturedir: Option<String>,
    /// Fallback directory for all asset files.
    pub assetdir: Option<String>,
    /// Whether a `limited`-style attribute left unwritten or `auto` may be
    /// decided by its range (MuJoCo's `autolimits`): with it off, a range
    /// other than `0 0` written without its `limited`, or with `auto`, is
    /// refused ([`TfAuto`]).
    pub autolimits: bool,
    /// Controls inertia computation from geoms.
    pub inertiafromgeom: InertiaFromGeom,
    /// The geom groups, both ends included, whose geoms give their body its
    /// inertia (MuJoCo's `inertiagrouprange`, default 0 to 5): a geom of
    /// another group neither counts in its body's mass nor is checked for a
    /// negative mass or density.
    pub inertiagrouprange: [i32; 2],
    /// Minimum mass for non-world bodies (0 = disabled).
    pub boundmass: f64,
    /// Minimum diagonal inertia for non-world bodies (0 = disabled).
    pub boundinertia: f64,
    /// Correct inertia matrix when triangle inequality is violated.
    pub balanceinertia: bool,
    /// Rescale all masses so total equals this value (-1 = disabled).
    pub settotalmass: f64,
    /// Strip directory components from asset file references.
    pub strippath: bool,
    /// Discard visual-only geoms during compilation.
    pub discardvisual: bool,
    /// Fuse static (jointless) bodies into their parent.
    pub fusestatic: bool,
    /// Fit a sphere, capsule, cylinder, ellipsoid or box that names a mesh to
    /// the mesh's bounding box in its own frame, rather than to its
    /// equivalent inertia box (MuJoCo's `fitaabb`).
    pub fitaabb: bool,
    /// The options of the actuators' length range, `<lengthrange>`'s
    /// (MuJoCo's `mjLROpt`, its defaults).
    pub lengthrange: sim_core::LengthRangeOpt,
    /// Align free joints to body frame.
    pub alignfree: bool,
    // Deferred attributes (stored, no behavior yet):
    /// Enable multi-threaded compilation.
    pub usethread: bool,
}

impl Default for MjcfCompiler {
    fn default() -> Self {
        Self {
            angle: AngleUnit::Degree,
            eulerseq: "xyz".to_string(),
            meshdir: None,
            texturedir: None,
            assetdir: None,
            autolimits: true,
            inertiafromgeom: InertiaFromGeom::Auto,
            inertiagrouprange: [0, 5],
            boundmass: 0.0,
            boundinertia: 0.0,
            balanceinertia: false,
            settotalmass: -1.0,
            strippath: false,
            discardvisual: false,
            fusestatic: false,
            fitaabb: false,
            lengthrange: sim_core::LengthRangeOpt::default(),
            usethread: true,
            alignfree: false,
        }
    }
}

// ============================================================================
// Simulation Options
// ============================================================================

/// Global simulation options from `<option>` element.
///
/// These settings control the core simulation parameters including
/// timestep, solver configuration, integration method, and physics options.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfOption {
    // ========== Core Simulation ==========
    /// Timestep in seconds (default: 0.002).
    pub timestep: f64,

    /// Integration method (default: Euler).
    pub integrator: MjcfIntegrator,

    // ========== Solver Configuration ==========
    /// Constraint solver algorithm (default: Newton).
    pub solver: MjcfSolverType,

    /// Maximum number of main solver iterations (default: 100).
    pub iterations: usize,

    /// Solver early termination tolerance (default: 1e-8).
    pub tolerance: f64,

    /// Maximum iterations for line search in CG/Newton solvers (default: 50).
    pub ls_iterations: usize,

    /// Line search gradient tolerance for Newton solver (default: 0.01).
    pub ls_tolerance: f64,

    /// Iterations for no-slip solver (default: 0 = disabled).
    pub noslip_iterations: usize,

    /// Tolerance for no-slip solver (default: 1e-6).
    pub noslip_tolerance: f64,

    /// Maximum iterations for GJK/EPA convex collision solver (default: 35).
    /// MuJoCo ref: `mjOption.ccd_iterations` in `mjmodel.h`.
    pub ccd_iterations: usize,

    /// Convergence tolerance for GJK/EPA convex collision solver (default: 1e-6).
    /// MuJoCo ref: `mjOption.ccd_tolerance` in `mjmodel.h`.
    pub ccd_tolerance: f64,

    /// Maximum Newton iterations for SDF closest-surface-point refinement (default: 10).
    /// MuJoCo ref: `mjOption.sdf_iterations` in `mjmodel.h`.
    pub sdf_iterations: usize,

    /// Number of initial sample points for SDF collision search (default: 40).
    /// Controls sampling density on non-SDF geom surfaces during SDF contact detection.
    /// MuJoCo ref: `mjOption.sdf_initpoints` in `mjmodel.h`.
    pub sdf_initpoints: usize,

    // ========== Contact Configuration ==========
    /// Friction cone type (default: Pyramidal).
    pub cone: MjcfConeType,

    /// Jacobian computation type (default: Auto, as MuJoCo).
    pub jacobian: MjcfJacobianType,

    /// Ratio of frictional-to-normal constraint impedance (default: 1.0).
    ///
    /// Higher values make friction constraints stiffer relative to normal forces.
    pub impratio: f64,

    // ========== Constraint Solver Tuning ==========
    /// Base regularization for PGS constraint matrix diagonal (default: 1e-6).
    /// CFM scales as `regularization + (1 - impedance) * regularization * 100`.
    /// Not an MJCF attribute: MuJoCo 3.5.0's schema refuses it on `<option>`,
    /// so only a model built in code sets it.
    pub regularization: f64,

    /// Friction smoothing factor — sharpness of tanh transition (default: 1000.0).
    /// Not an MJCF attribute: MuJoCo 3.5.0's schema refuses it on `<option>`,
    /// so only a model built in code sets it.
    pub friction_smoothing: f64,

    // ========== Physics Environment ==========
    /// Gravity vector (default: 0 0 -9.81).
    pub gravity: Vector3<f64>,

    /// Wind/medium velocity vector (default: 0 0 0).
    pub wind: Vector3<f64>,

    /// Global magnetic flux direction (default: 0 -0.5 0).
    pub magnetic: Vector3<f64>,

    /// Medium density for lift/drag forces in kg/m³ (default: 0 = disabled).
    pub density: f64,

    /// Medium viscosity (default: 0 = disabled).
    pub viscosity: f64,

    // ========== Overrides ==========
    /// The margin every contact takes under `<flag override>`: MuJoCo's
    /// default 0, and a written one as written, a negative one too.
    pub o_margin: f64,

    /// Override contact solimp parameters.
    pub o_solimp: Option<Prefix<5>>,

    /// Override contact solref parameters.
    pub o_solref: Option<Prefix<2>>,

    /// Override contact friction coefficients.
    pub o_friction: Option<Prefix<5>>,

    // ========== Sleep ==========
    /// Velocity threshold for body sleeping (default: 1e-4).
    pub sleep_tolerance: f64,

    // ========== Per-group actuator disabling ==========
    /// Bitmask parsed from `actuatorgroupdisable` attribute.
    /// Bit `i` set = group `i` disabled. Parsed from space-separated group IDs (0–30).
    pub actuatorgroupdisable: u32,

    // ========== Flags (child element) ==========
    /// Simulation flags controlling feature enable/disable.
    pub flag: MjcfFlag,
}

impl Default for MjcfOption {
    fn default() -> Self {
        Self {
            // Core simulation
            timestep: 0.002, // MuJoCo default
            integrator: MjcfIntegrator::default(),

            // Solver configuration
            solver: MjcfSolverType::default(),
            iterations: 100,
            tolerance: 1e-8,
            ls_iterations: 50,
            ls_tolerance: 0.01,
            noslip_iterations: 0,
            noslip_tolerance: 1e-6,
            ccd_iterations: 35,
            ccd_tolerance: 1e-6,
            sdf_iterations: 10,
            sdf_initpoints: 40,

            // Contact configuration
            cone: MjcfConeType::default(),
            jacobian: MjcfJacobianType::default(),
            impratio: 1.0,
            regularization: 1e-6,
            friction_smoothing: 1000.0,

            // Physics environment
            gravity: Vector3::new(0.0, 0.0, -9.81), // Z-up convention
            wind: Vector3::zeros(),
            magnetic: Vector3::new(0.0, -0.5, 0.0),
            density: 0.0,
            viscosity: 0.0,

            // Overrides, used under `<flag override>`
            o_margin: 0.0,
            o_solimp: None,
            o_solref: None,
            o_friction: None,

            // Sleep
            sleep_tolerance: 1e-4,

            // Per-group actuator disabling
            actuatorgroupdisable: 0,

            // Flags
            flag: MjcfFlag::default(),
        }
    }
}

impl MjcfOption {
    /// Check if gravity is enabled (flag and non-zero gravity vector).
    #[must_use]
    pub fn gravity_enabled(&self) -> bool {
        self.flag.gravity && self.gravity.norm() > 1e-10
    }

    /// Check if contacts are enabled.
    #[must_use]
    pub fn contacts_enabled(&self) -> bool {
        self.flag.contact
    }
}

// ============================================================================
// Default Classes
// ============================================================================

/// Default parameter class from `<default>` element.
///
/// MJCF supports inheritance hierarchies of default classes.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfDefault {
    /// Class name (empty string for root default).
    pub class: String,
    /// Parent class name (for inheritance).
    pub parent_class: Option<String>,
    /// Default joint parameters.
    pub joint: Option<MjcfJointDefaults>,
    /// Default geom parameters.
    pub geom: Option<MjcfGeomDefaults>,
    /// The actuator elements this block writes, in order (`<motor>`,
    /// `<position>`, ...; no name, class or target). MuJoCo keeps one
    /// actuator default per class, which each writes in place
    /// (`OneActuator`), so two kinds in one class, or a class used by
    /// another kind, build what MuJoCo builds.
    pub actuators: Vec<MjcfActuator>,
    /// Default tendon parameters.
    pub tendon: Option<MjcfTendonDefaults>,
    /// Default sensor parameters.
    pub sensor: Option<MjcfSensorDefaults>,
    /// Default mesh parameters.
    pub mesh: Option<MjcfMeshDefaults>,
    /// Default site parameters.
    pub site: Option<MjcfSiteDefaults>,
    /// Default pair parameters.
    pub pair: Option<MjcfPairDefaults>,
    /// Default equality constraint parameters.
    pub equality: Option<MjcfEqualityDefaults>,
    /// Its `<camera>`: one with no name, class or target ([`MjcfCamera`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub camera: Option<MjcfCamera>,
    /// Its `<light>`: one with no name, class, target or texture.
    #[cfg_attr(feature = "serde", serde(default))]
    pub light: Option<MjcfLight>,
    /// Its `<material>`: one with no name or class ([`MjcfMaterial`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub material: Option<MjcfMaterial>,
}

/// Default joint parameters.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfJointDefaults {
    /// Joint type.
    pub joint_type: Option<MjcfJointType>,
    /// Joint position relative to body frame.
    pub pos: Option<Vector3<f64>>,
    /// Position limits enabled.
    pub limited: Option<TfAuto>,
    /// Joint axis.
    pub axis: Option<Vector3<f64>>,
    /// Joint reference position.
    pub ref_pos: Option<f64>,
    /// Spring equilibrium position.
    pub spring_ref: Option<f64>,
    /// Damping coefficient.
    pub damping: Option<f64>,
    /// Spring stiffness.
    pub stiffness: Option<f64>,
    /// The spring's time constant and damping ratio, from which MuJoCo's
    /// compiler makes the joint's stiffness and damping (`AutoSpringDamper`,
    /// `Model::auto_spring_damper`); `0 0`, its default, makes none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub springdamper: Option<[f64; 2]>,
    /// Armature (rotor inertia).
    pub armature: Option<f64>,
    /// Friction loss.
    pub frictionloss: Option<f64>,
    /// Visualization group (0–5).
    pub group: Option<i32>,
    /// Position limit range [lower, upper].
    pub range: Option<(f64, f64)>,
    /// Solver reference parameters for joint limits [timeconst, dampratio].
    pub solref_limit: Option<Prefix<2>>,
    /// Solver impedance parameters for joint limits [d0, d_width, width, midpoint, power].
    pub solimp_limit: Option<Prefix<5>>,
    /// Solver reference parameters for friction loss [timeconst, dampratio].
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    pub solimpfriction: Option<Prefix<5>>,
    /// Gravity compensation routing via actuator.
    pub actuatorgravcomp: Option<bool>,
    /// Whether the actuator force on the joint is limited; `None` as `Auto`
    /// ([`TfAuto`]), MuJoCo 3.5.0's joint default (`user_init.c:101`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrclimited: Option<TfAuto>,
    /// The actuator force range [lower, upper].
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrcrange: Option<(f64, f64)>,
    /// Joint limit activation margin.
    pub margin: Option<f64>,
    /// Per-element user data for default class inheritance.
    pub user: Option<Vec<f64>>,
}

/// Default geom parameters.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfGeomDefaults {
    /// Geom type.
    pub geom_type: Option<MjcfGeomType>,
    /// Friction coefficients.
    pub friction: Option<Prefix<3>>,
    /// Density for mass computation.
    pub density: Option<f64>,
    /// Explicit mass (overrides density).
    pub mass: Option<f64>,
    /// RGBA color.
    pub rgba: Option<Vector4<f64>>,
    /// Collision enabled.
    pub contype: Option<i32>,
    /// Collision affinity.
    pub conaffinity: Option<i32>,
    /// Contact dimensionality.
    pub condim: Option<i32>,
    /// Contact priority.
    pub priority: Option<i32>,
    /// Solver mixing weight.
    pub solmix: Option<f64>,
    /// Contact margin.
    pub margin: Option<f64>,
    /// Contact gap.
    pub gap: Option<f64>,
    /// Solver reference parameters for contacts [timeconst, dampratio].
    pub solref: Option<Prefix<2>>,
    /// Solver impedance parameters for contacts [d0, d_width, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Visualization group (0–5).
    pub group: Option<i32>,
    /// Default position.
    pub pos: Option<Vector3<f64>>,
    /// Default quaternion orientation (w, x, y, z).
    pub quat: Option<Vector4<f64>>,
    /// Default euler angles (degrees).
    pub euler: Option<Vector3<f64>>,
    /// Default axis-angle (x, y, z, angle).
    pub axisangle: Option<Vector4<f64>>,
    /// Default two-axis frame (x-axis 3, y-axis 3).
    pub xyaxes: Option<[f64; 6]>,
    /// Default z-axis (minimal rotation from Z).
    pub zaxis: Option<Vector3<f64>>,
    /// Default size: one to three numbers, over its parent class's in the
    /// first places (MuJoCo's `ReadAttr` with `exact` false,
    /// `xml_native_reader.cc:1854`).
    pub size: Option<Prefix<3>>,
    /// Default fromto specification [x1, y1, z1, x2, y2, z2].
    pub fromto: Option<[f64; 6]>,
    /// Default mesh asset name.
    pub mesh: Option<String>,
    /// Default height field asset name.
    pub hfield: Option<String>,
    /// Default `fitscale`.
    pub fitscale: Option<f64>,
    /// Default material asset name.
    pub material: Option<String>,
    /// Fluid shape for ellipsoid fluid model: `"none"` or `"ellipsoid"`.
    pub fluidshape: Option<FluidShape>,
    /// Fluid coefficients `[C_blunt, C_slender, C_ang, C_K, C_M]`.
    pub fluidcoef: Option<Prefix<5>>,
    /// Per-element user data for default class inheritance.
    pub user: Option<Vec<f64>>,
    /// Default shell inertia for primitive geoms.
    pub shellinertia: Option<bool>,
}

/// Default tendon parameters.
///
/// MuJoCo tendons can have these defaults specified in the `<default>` element.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTendonDefaults {
    /// Range limits [lower, upper] for tendon length.
    pub range: Option<(f64, f64)>,
    /// Whether range limits are enabled.
    pub limited: Option<TfAuto>,
    /// Stiffness coefficient.
    pub stiffness: Option<f64>,
    /// Damping coefficient.
    pub damping: Option<f64>,
    /// Friction loss.
    pub frictionloss: Option<f64>,
    /// Spring rest length pair (low, high) for deadband spring.
    pub springlength: Option<(f64, f64)>,
    /// Tendon width for visualization.
    pub width: Option<f64>,
    /// RGBA color for visualization.
    pub rgba: Option<Vector4<f64>>,
    /// Visualization group (0–5).
    pub group: Option<i32>,
    /// Solver reference parameters for tendon limits [timeconst, dampratio].
    pub solref_limit: Option<Prefix<2>>,
    /// Solver impedance parameters for tendon limits [d0, d_width, width, midpoint, power].
    pub solimp_limit: Option<Prefix<5>>,
    /// Solver reference parameters for friction loss [timeconst, dampratio].
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    pub solimpfriction: Option<Prefix<5>>,
    /// Contact margin for tendon limits.
    pub margin: Option<f64>,
    /// Default material asset name.
    pub material: Option<String>,
    /// Per-element user data for default class inheritance.
    pub user: Option<Vec<f64>>,
}

/// Default sensor parameters, from a `<default>` class's `<sensor>`.
///
/// This crate reads them; MuJoCo 3.5.0's schema refuses a `<sensor>` in a
/// `<default>` (ledger L393).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSensorDefaults {
    /// Noise standard deviation.
    pub noise: Option<f64>,
    /// The cutoff a sensor of this class takes when it writes none.
    pub cutoff: Option<f64>,
    /// User-defined data fields.
    pub user: Option<Vec<f64>>,
}

/// Default mesh parameters.
///
/// MuJoCo mesh loading can have these defaults specified in the `<default>` element.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfMeshDefaults {
    /// Mesh scale factors [x, y, z].
    pub scale: Option<Vector3<f64>>,
    /// Maximum convex hull vertices, as written: `-1` for no limit, or at
    /// least 4. `None` where the class does not write it.
    pub maxhullvert: Option<i32>,
    /// Default mesh inertia mode from `<default><mesh inertia="..."/>`.
    pub inertia: Option<MeshInertia>,
}

// ============================================================================
// Assets
// ============================================================================

/// A mesh asset from `<mesh>` element in the `<asset>` section.
///
/// MuJoCo meshes can reference external files or contain embedded vertices.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfMesh {
    /// Asset name (used to reference the mesh from geoms). An empty name is
    /// the file's, without its directory and last extension, as MuJoCo names
    /// it; the build gives it that name, so a parsed model's mesh keeps it
    /// empty until then.
    pub name: String,
    /// The default class it takes, by name; none for the main class.
    pub class: Option<String>,
    /// File path for external mesh (STL, OBJ, etc.).
    pub file: Option<String>,
    /// The file's format as a content type (`content_type`), as MuJoCo 3.5.0
    /// reads one: `type/subtype`, with any `;parameter=value`; unwritten or
    /// empty, the file's extension names its format.
    pub content_type: Option<String>,
    /// Scale factor for the mesh vertices.
    pub scale: Option<Vector3<f64>>,
    /// The mesh's reference position (`refpos`), (0, 0, 0) unwritten: its
    /// vertices are moved by minus it, before `refquat` turns them and
    /// `scale` scales them, as MuJoCo 3.5.0 transforms a mesh
    /// (`mjCMesh::ApplyTransformations`, `user_mesh.cc:1440-1505`).
    pub refpos: Vector3<f64>,
    /// The mesh's reference orientation (`refquat`, w x y z), (1, 0, 0, 0)
    /// unwritten: its vertices are turned by its inverse, made unit as MuJoCo
    /// makes it, after `refpos` and before `scale`.
    pub refquat: [f64; 4],
    /// The written vertices (`vertex`), three numbers each, as written: a
    /// count that is not a multiple of 3 is refused when the model is
    /// built, as MuJoCo 3.5.0 refuses it. Taken where the mesh's file gives
    /// none; refused beside a file that gives some.
    pub vertex: Option<Vec<f64>>,
    /// The written vertex normals (`normal`), three numbers each, as
    /// written. MuJoCo 3.5.0 checks their count and refuses them beside a
    /// file that gives normals; this crate checks them as it does and does
    /// not use them otherwise.
    pub normal: Option<Vec<f64>>,
    /// The written texture coordinates (`texcoord`), two numbers each, as
    /// written; checked as MuJoCo 3.5.0 checks them and not used otherwise.
    pub texcoord: Option<Vec<f64>>,
    /// The written faces (`face`), three vertex indices each, as written:
    /// a negative or missing index is refused when the model is built, as
    /// MuJoCo 3.5.0 refuses it. Taken where the mesh's file gives none.
    pub face: Option<Vec<i32>>,
    /// Maximum convex hull vertices, as written (MuJoCo's `maxhullvert`):
    /// `-1` for no limit, or at least 4; a `-1` written here is kept over a
    /// class's limit, as MuJoCo keeps it. `None` where neither the mesh nor
    /// its class writes it (MuJoCo's default, `-1`).
    pub maxhullvert: Option<i32>,
    /// Mesh inertia computation mode. `None` = not specified in XML
    /// (MuJoCo's default, `Legacy`, at build time).
    pub inertia: Option<MeshInertia>,
    /// Whether it holds a `<plugin>`, which MuJoCo makes the mesh, or a
    /// field over it, from (refused when built: registry D-MESH-PLUGIN).
    pub plugin: bool,
    /// The material it names, which a geom of it naming none takes
    /// (`mjCGeom::get_material`, `user_objects.cc:3628-3633`); an empty one
    /// is none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub material: Option<String>,
}

impl Default for MjcfMesh {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            file: None,
            content_type: None,
            scale: None,
            refpos: Vector3::zeros(),
            refquat: [1.0, 0.0, 0.0, 0.0],
            vertex: None,
            normal: None,
            texcoord: None,
            face: None,
            maxhullvert: None,
            inertia: None,
            plugin: false,
            material: None,
        }
    }
}

/// Height field asset parsed from `<hfield>` element in MJCF, as MuJoCo
/// 3.5.0's reader takes it (`xml_native_reader.cc:3403-3458`).
///
/// Its data is its file's where it names one, else its own: `nrow` rows of
/// `ncol` elevations, or as many zeros where it writes none. The builder
/// compiles either as MuJoCo's `mjCHField::Compile` does (see
/// `compile_hfield` in the builder).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfHfield {
    /// Asset name (referenced by `<geom hfield="...">`). An empty name is the
    /// file's, as a mesh's (see [`MjcfMesh::name`]).
    pub name: String,
    /// Size: `[x, y, z_top, z_bottom]`.
    /// x/y = half-extents; z_top = elevation scale; z_bottom = base depth.
    pub size: [f64; 4],
    /// Number of rows (Y samples), as written; 0 where unwritten. Not read
    /// beside a file, whose data gives the grid.
    pub nrow: i32,
    /// Number of columns (X samples), as written; 0 where unwritten. Not
    /// read beside a file.
    pub ncol: i32,
    /// The elevations as written, `nrow` rows of `ncol`, the document's
    /// first row the field's last (its highest Y). Read only where no file
    /// is named and both counts are positive, as MuJoCo reads it; `None`
    /// otherwise, and where unwritten.
    pub elevation: Option<Vec<f64>>,
    /// The file of its data: a PNG, or MuJoCo's own height-field format.
    pub file: Option<String>,
    /// The file's format as a content type (`content_type`), as MuJoCo
    /// 3.5.0 reads it: `image/png` or `image/vnd.mujoco.hfield`. Unwritten,
    /// the file's extension gives it.
    pub content_type: Option<String>,
}

impl MjcfMesh {
    /// Create a new mesh asset with a name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Default::default()
        }
    }

    /// Create a mesh asset from a file path.
    #[must_use]
    pub fn from_file(name: impl Into<String>, file: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            file: Some(file.into()),
            ..Default::default()
        }
    }

    /// Set the scale factor.
    #[must_use]
    pub fn with_scale(mut self, scale: Vector3<f64>) -> Self {
        self.scale = Some(scale);
        self
    }

    /// Check if this mesh has embedded data.
    #[must_use]
    pub fn has_embedded_data(&self) -> bool {
        self.vertex.is_some()
    }

    /// Check if this mesh references an external file.
    #[must_use]
    pub fn has_file(&self) -> bool {
        self.file.is_some()
    }

    /// Get the number of embedded vertices (if any).
    #[must_use]
    pub fn vertex_count(&self) -> usize {
        self.vertex.as_ref().map_or(0, |v| v.len() / 3)
    }

    /// Get embedded vertices as Point3 array.
    #[must_use]
    pub fn vertices_as_points(&self) -> Vec<Point3<f64>> {
        let scale = self.scale.unwrap_or(Vector3::new(1.0, 1.0, 1.0));
        self.vertex.as_ref().map_or_else(Vec::new, |v| {
            v.chunks_exact(3)
                .map(|c| Point3::new(c[0] * scale.x, c[1] * scale.y, c[2] * scale.z))
                .collect()
        })
    }
}

/// Default site parameters.
///
/// MuJoCo sites can have these defaults specified in the `<default>` element.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSiteDefaults {
    /// Site type (sphere, capsule, ellipsoid, cylinder, box, sdf).
    pub site_type: Option<String>,
    /// Site size.
    pub size: Option<Prefix<3>>,
    /// RGBA color.
    pub rgba: Option<Vector4<f64>>,
    /// Visualization group (0–5).
    pub group: Option<i32>,
    /// Default position.
    pub pos: Option<Vector3<f64>>,
    /// Default quaternion orientation (w, x, y, z).
    pub quat: Option<Vector4<f64>>,
    /// Default euler angles (degrees).
    pub euler: Option<Vector3<f64>>,
    /// Default axis-angle (x, y, z, angle).
    pub axisangle: Option<Vector4<f64>>,
    /// Default two-axis frame (x-axis 3, y-axis 3).
    pub xyaxes: Option<[f64; 6]>,
    /// Default z-axis (minimal rotation from Z).
    pub zaxis: Option<Vector3<f64>>,
    /// Default segment (from x, y, z, to x, y, z).
    pub fromto: Option<[f64; 6]>,
    /// Default material asset name.
    pub material: Option<String>,
    /// Per-element user data for default class inheritance.
    pub user: Option<Vec<f64>>,
}

/// Default pair parameters (from `<default><pair .../>`).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfPairDefaults {
    /// Contact dimensionality (1, 3, 4, 6).
    pub condim: Option<i32>,
    /// 5-element friction: [tan1, tan2, torsional, roll1, roll2].
    pub friction: Option<Prefix<5>>,
    /// Solver reference (normal direction).
    pub solref: Option<Prefix<2>>,
    /// Solver reference (friction directions).
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance.
    pub solimp: Option<Prefix<5>>,
    /// Distance threshold for contact activation.
    pub margin: Option<f64>,
    /// Contact included if distance < margin - gap.
    pub gap: Option<f64>,
}

/// Defaults for equality constraints.
///
/// Applies to all 5 types (connect, weld, joint, tendon, distance).
/// MuJoCo uses a single `<equality>` default per class — not per-type.
/// Only 3 fields are defaultable: active, solref, solimp.
/// MuJoCo ref: `OneEquality()` in `xml_native_reader.cc` (defaults context).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfEqualityDefaults {
    /// Whether the constraint is initially active.
    pub active: Option<bool>,
    /// Solver reference parameters [timeconst, dampratio].
    pub solref: Option<Prefix<2>>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
}

// ============================================================================
// Inertial Properties
// ============================================================================

/// Inertial properties from `<inertial>` element.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfInertial {
    /// Position of center of mass relative to body frame.
    pub pos: Vector3<f64>,
    /// Orientation of principal axes (quaternion: w x y z).
    pub quat: Vector4<f64>,
    /// The principal axes as Euler angles, in place of `quat` (MuJoCo's
    /// inertial orientation alternatives, at most one written).
    pub euler: Option<Vector3<f64>>,
    /// The principal axes as an axis and an angle, in place of `quat`.
    pub axisangle: Option<Vector4<f64>>,
    /// The principal axes' x and y directions, in place of `quat`.
    pub xyaxes: Option<[f64; 6]>,
    /// The principal z axis's direction, in place of `quat`.
    pub zaxis: Option<Vector3<f64>>,
    /// Mass in kg.
    pub mass: f64,
    /// Diagonal inertia (Ixx, Iyy, Izz) - if specified.
    pub diaginertia: Option<Vector3<f64>>,
    /// Full inertia tensor (Ixx, Iyy, Izz, Ixy, Ixz, Iyz) - if specified.
    pub fullinertia: Option<[f64; 6]>,
}

impl Default for MjcfInertial {
    fn default() -> Self {
        Self {
            pos: Vector3::zeros(),
            quat: Vector4::new(1.0, 0.0, 0.0, 0.0), // Identity quaternion (w, x, y, z)
            euler: None,
            axisangle: None,
            xyaxes: None,
            zaxis: None,
            mass: 1.0,
            diaginertia: None,
            fullinertia: None,
        }
    }
}

impl MjcfInertial {
    /// An inertial of `mass` with no inertia written, which MuJoCo, and the
    /// loader, give the moments 0 (`mjs_defaultBody`, `user_init.c:75-76`).
    #[must_use]
    pub fn with_mass(mass: f64) -> Self {
        Self {
            mass,
            ..Default::default()
        }
    }

    /// Convert to 3x3 inertia matrix; with no inertia written, 0, as MuJoCo
    /// and the loader give it.
    #[must_use]
    pub fn inertia_matrix(&self) -> Matrix3<f64> {
        if let Some(diag) = self.diaginertia {
            // Diagonal inertia
            Matrix3::from_diagonal(&diag)
        } else if let Some(full) = self.fullinertia {
            // Full inertia tensor: [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]
            Matrix3::new(
                full[0], full[3], full[4], // Row 0: Ixx, Ixy, Ixz
                full[3], full[1], full[5], // Row 1: Ixy, Iyy, Iyz
                full[4], full[5], full[2], // Row 2: Ixz, Iyz, Izz
            )
        } else {
            Matrix3::zeros()
        }
    }

    /// Get quaternion as UnitQuaternion.
    #[must_use]
    pub fn rotation(&self) -> UnitQuaternion<f64> {
        // MJCF uses (w, x, y, z) order
        let q = nalgebra::Quaternion::new(self.quat[0], self.quat[1], self.quat[2], self.quat[3]);
        UnitQuaternion::from_quaternion(q)
    }
}

// ============================================================================
// Geometry Types
// ============================================================================

/// Fluid shape attribute for per-geom fluid model dispatch.
///
/// Controls whether a geom participates in the ellipsoid fluid model.
/// When `Ellipsoid`, `geom_fluid[0]` is set to 1.0 (master switch on).
/// When `None`, `geom_fluid` remains all zeros (inertia-box model used for body).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum FluidShape {
    /// Inertia-box model (body-level, legacy). Default.
    #[default]
    None,
    /// Ellipsoid model (per-geom, advanced).
    Ellipsoid,
}

/// Geometry type from MJCF.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfGeomType {
    /// Plane (infinite).
    Plane,
    /// Sphere with radius.
    Sphere,
    /// Capsule (cylinder with hemispherical caps).
    Capsule,
    /// Box with half-extents.
    Box,
    /// Cylinder (Z-aligned).
    Cylinder,
    /// Ellipsoid with semi-axes.
    Ellipsoid,
    /// Mesh from file.
    Mesh,
    /// Height field.
    Hfield,
    /// Signed distance field.
    Sdf,
}

impl MjcfGeomType {
    /// The geom type a keyword names, exactly as written (MuJoCo's
    /// `geom_map`, `xml_native_reader.cc`).
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "plane" => Some(Self::Plane),
            "sphere" => Some(Self::Sphere),
            "capsule" => Some(Self::Capsule),
            "box" => Some(Self::Box),
            "cylinder" => Some(Self::Cylinder),
            "ellipsoid" => Some(Self::Ellipsoid),
            "mesh" => Some(Self::Mesh),
            "hfield" => Some(Self::Hfield),
            "sdf" => Some(Self::Sdf),
            _ => None,
        }
    }

    /// Get the name of this geom type.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Plane => "plane",
            Self::Sphere => "sphere",
            Self::Capsule => "capsule",
            Self::Box => "box",
            Self::Cylinder => "cylinder",
            Self::Ellipsoid => "ellipsoid",
            Self::Mesh => "mesh",
            Self::Hfield => "hfield",
            Self::Sdf => "sdf",
        }
    }
}

/// Geometry from `<geom>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfGeom {
    /// Optional name.
    pub name: Option<String>,
    /// Default class.
    pub class: Option<String>,
    /// Geom type (None = not explicitly set, inherits from defaults or falls back to Sphere).
    pub geom_type: Option<MjcfGeomType>,
    /// Position relative to body frame.
    pub pos: Option<Vector3<f64>>,
    /// Orientation (quaternion: w x y z).
    pub quat: Option<Vector4<f64>>,
    /// Alternative orientation as euler angles (degrees, XYZ order).
    pub euler: Option<Vector3<f64>>,
    /// Alternative orientation as axis-angle (x, y, z, angle).
    pub axisangle: Option<Vector4<f64>>,
    /// Alternative orientation as two axes (x-axis 3 floats, y-axis 3 floats).
    pub xyaxes: Option<[f64; 6]>,
    /// Alternative orientation as z-axis (minimal rotation from Z).
    pub zaxis: Option<Vector3<f64>>,
    /// The `<frame>` holding this geom, composed with the frames holding that
    /// one (its position, and its orientation made unit, w x y z), kept by
    /// frame expansion and composed into the geom's pose last, after the
    /// geom's own orientation and its mesh's frame, as MuJoCo 3.5.0's
    /// `mjCGeom::Compile` composes it (`user_objects.cc:3831-3834`). `None`
    /// as read; frame expansion sets it, replacing what a geom built in code
    /// holds.
    #[cfg_attr(feature = "serde", serde(default))]
    pub frame: Option<(Vector3<f64>, Vector4<f64>)>,
    /// Size parameters: one to three numbers as written, over its class's in
    /// the first places (`None`: none written); a place neither writes is
    /// MuJoCo's default 0 (`user_init.c:109-110`). The loader refuses a size
    /// MuJoCo's `checksize` refuses (`user_objects.cc:152-167`).
    /// - Sphere: `[radius]`
    /// - Capsule, cylinder: `[radius, half-length]`
    /// - Box: `[x, y, z]` half-extents
    /// - Ellipsoid: `[x, y, z]` radii
    /// - Plane: `[x, y, spacing]` (spacing for grid visualization)
    pub size: Option<Prefix<3>>,
    /// Alternative specification using fromto (start and end points).
    pub fromto: Option<[f64; 6]>,
    /// Friction coefficients [sliding, torsional, rolling].
    pub friction: Option<Prefix<3>>,
    /// Density for mass computation (kg/m³).
    pub density: Option<f64>,
    /// Explicit mass (overrides density).
    pub mass: Option<f64>,
    /// RGBA color.
    pub rgba: Option<Vector4<f64>>,
    /// Collision type bitmask.
    pub contype: Option<i32>,
    /// Collision affinity bitmask.
    pub conaffinity: Option<i32>,
    /// Contact dimensionality (condim).
    pub condim: Option<i32>,
    /// Mesh asset name: a mesh or SDF geom's mesh, or the mesh a sphere,
    /// capsule, cylinder, ellipsoid or box is fitted to.
    pub mesh: Option<String>,
    /// Height field asset name (for type="hfield").
    pub hfield: Option<String>,
    /// The factor a sphere, capsule, cylinder, ellipsoid or box fitted to
    /// the mesh it names scales its three sizes by (`None` is MuJoCo's 1,
    /// `user_init.c:146`).
    pub fitscale: Option<f64>,
    /// Solver reference parameters for contacts [timeconst, dampratio].
    /// Controls contact softness/stiffness.
    pub solref: Option<Prefix<2>>,
    /// Solver impedance parameters for contacts [d0, d_width, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Contact priority. When priorities differ, higher-priority geom's params win.
    pub priority: Option<i32>,
    /// Solver mixing weight for contact parameter combination (default 1.0).
    pub solmix: Option<f64>,
    /// Contact margin — expands collision detection distance.
    pub margin: Option<f64>,
    /// Contact gap — creates buffer zone within margin where no force is applied.
    pub gap: Option<f64>,
    /// Visualization group (0–5). Default 0.
    pub group: Option<i32>,
    /// Material asset name (for rendering).
    pub material: Option<String>,
    /// Fluid shape for ellipsoid fluid model: `"none"` or `"ellipsoid"`.
    pub fluidshape: Option<FluidShape>,
    /// Fluid coefficients `[C_blunt, C_slender, C_ang, C_K, C_M]`.
    pub fluidcoef: Option<Prefix<5>>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
    /// Shell inertia for primitive geoms. `None` = not specified (volume).
    /// `Some(true)` = shell inertia. Rejected on mesh geoms.
    /// MuJoCo: `shellinertia` attribute, maps to `mjtGeomInertia`.
    pub shellinertia: Option<bool>,
    /// Plugin reference (SDF plugin on this geom). §66.
    pub plugin: Option<MjcfPluginRef>,
}

impl Default for MjcfGeom {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            geom_type: None,
            pos: None,
            quat: None,
            euler: None,
            axisangle: None,
            xyaxes: None,
            zaxis: None,
            frame: None,
            size: None,
            fromto: None,
            friction: None,
            density: None,
            mass: None,
            rgba: None,
            contype: None,
            conaffinity: None,
            condim: None,
            mesh: None,
            hfield: None,
            fitscale: None,
            solref: None,
            solimp: None,
            priority: None,
            solmix: None,
            margin: None,
            gap: None,
            group: None,
            material: None,
            fluidshape: None,
            fluidcoef: None,
            user: Vec::new(),
            shellinertia: None,
            plugin: None,
        }
    }
}

impl MjcfGeom {
    /// Create a sphere geom.
    #[must_use]
    pub fn sphere(radius: f64) -> Self {
        Self {
            geom_type: Some(MjcfGeomType::Sphere),
            size: Prefix::new(&[radius]),
            ..Default::default()
        }
    }

    /// Create a box geom.
    #[must_use]
    pub fn box_shape(half_extents: Vector3<f64>) -> Self {
        Self {
            geom_type: Some(MjcfGeomType::Box),
            size: Some(Prefix::full([
                half_extents.x,
                half_extents.y,
                half_extents.z,
            ])),
            ..Default::default()
        }
    }

    /// Create a capsule geom.
    #[must_use]
    pub fn capsule(radius: f64, half_length: f64) -> Self {
        Self {
            geom_type: Some(MjcfGeomType::Capsule),
            size: Prefix::new(&[radius, half_length]),
            ..Default::default()
        }
    }

    /// The geom's orientation from its quaternion or alternative, as the
    /// builder resolves it with `compiler` (MuJoCo 3.5.0's
    /// `ResolveOrientation`); a `fromto`, which replaces it, is not read.
    ///
    /// # Errors
    ///
    /// An alternative MuJoCo refuses as too small to make unit, or an
    /// euler beside an `eulerseq` with a letter other than x, y, z, X, Y, Z.
    pub fn rotation(&self, compiler: &MjcfCompiler) -> crate::error::Result<UnitQuaternion<f64>> {
        crate::builder::orientation::resolve_orientation(
            self.quat.unwrap_or(Vector4::new(1.0, 0.0, 0.0, 0.0)),
            self.euler,
            self.axisangle,
            self.xyaxes,
            self.zaxis,
            compiler,
        )
        .map_err(|e| e.on("geom"))
    }
}

// ============================================================================
// Joint Types
// ============================================================================

/// Joint type from MJCF.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfJointType {
    /// Hinge/revolute joint (1 DOF rotation).
    Hinge,
    /// Slide/prismatic joint (1 DOF translation).
    Slide,
    /// Ball/spherical joint (3 DOF rotation).
    Ball,
    /// Free joint (6 DOF).
    Free,
}

impl MjcfJointType {
    /// The joint type a keyword names, exactly as written (MuJoCo's
    /// `joint_map`, `xml_native_reader.cc`).
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "hinge" => Some(Self::Hinge),
            "slide" => Some(Self::Slide),
            "ball" => Some(Self::Ball),
            "free" => Some(Self::Free),
            _ => None,
        }
    }

    /// Get degrees of freedom.
    #[must_use]
    pub fn dof(&self) -> usize {
        match self {
            Self::Hinge | Self::Slide => 1,
            Self::Ball => 3,
            Self::Free => 6,
        }
    }
}

impl Default for MjcfJointType {
    fn default() -> Self {
        Self::Hinge
    }
}

/// Joint from `<joint>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfJoint {
    /// Joint name; empty where the document writes none, as MuJoCo 3.5.0
    /// leaves an unnamed joint (ledger L377).
    pub name: String,
    /// Default class.
    pub class: Option<String>,
    /// Joint type.
    pub joint_type: Option<MjcfJointType>,
    /// Written as `<freejoint>`, which MuJoCo 3.5.0 makes without defaults
    /// (`mjs_addFreeJoint`): it takes no class.
    pub freejoint: bool,
    /// A `<freejoint>`'s `align`: whether its body's frame is moved onto the
    /// body's inertial frame, `Auto` (and `None`, as MuJoCo 3.5.0's default
    /// `mjALIGNFREE_AUTO`) following `<compiler alignfree>`
    /// (`xml_native_reader.cc:3576`). MuJoCo's schema gives a `<joint>` none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub align: Option<TfAuto>,
    /// Joint position relative to body frame.
    pub pos: Option<Vector3<f64>>,
    /// Joint axis (for hinge and slide).
    pub axis: Option<Vector3<f64>>,
    /// Whether position limits are enabled; `None` as `Auto` ([`TfAuto`]).
    pub limited: Option<TfAuto>,
    /// Position limit range [lower, upper].
    pub range: Option<(f64, f64)>,
    /// Joint reference position.
    pub ref_pos: Option<f64>,
    /// Spring equilibrium position.
    pub spring_ref: Option<f64>,
    /// Damping coefficient.
    pub damping: Option<f64>,
    /// Spring stiffness.
    pub stiffness: Option<f64>,
    /// The spring's time constant and damping ratio, from which MuJoCo's
    /// compiler makes the joint's stiffness and damping (`AutoSpringDamper`,
    /// `Model::auto_spring_damper`); `0 0`, its default, makes none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub springdamper: Option<[f64; 2]>,
    /// Armature (rotor inertia) - added to diagonal of inertia matrix.
    pub armature: Option<f64>,
    /// Friction loss.
    pub frictionloss: Option<f64>,
    /// Visualization group (0–5). Default 0.
    pub group: Option<i32>,
    /// Solver reference parameters for joint limits [timeconst, dampratio].
    /// Controls how stiffly/softly limits are enforced.
    pub solref_limit: Option<Prefix<2>>,
    /// Solver impedance parameters for joint limits [d0, d_width, width, midpoint, power].
    pub solimp_limit: Option<Prefix<5>>,
    /// Solver reference parameters for friction loss [timeconst, dampratio].
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    pub solimpfriction: Option<Prefix<5>>,
    /// If true, gravcomp routes through `qfrc_actuator` instead of `qfrc_passive`.
    pub actuatorgravcomp: Option<bool>,
    /// Whether the actuator force on the joint is limited; `None` as `Auto`
    /// ([`TfAuto`]), MuJoCo 3.5.0's joint default (`user_init.c:101`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrclimited: Option<TfAuto>,
    /// The actuator force range [lower, upper].
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrcrange: Option<(f64, f64)>,
    /// Joint limit activation margin.
    pub margin: Option<f64>,
    /// Body this joint belongs to (set during parsing).
    pub body: Option<String>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
}

impl Default for MjcfJoint {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            joint_type: None,
            freejoint: false,
            align: None,
            pos: None,
            axis: None,
            limited: None,
            range: None,
            ref_pos: None,
            spring_ref: None,
            damping: None,
            stiffness: None,
            springdamper: None,
            armature: None,
            frictionloss: None,
            group: None,
            solref_limit: None,
            solimp_limit: None,
            solreffriction: None,
            solimpfriction: None,
            actuatorgravcomp: None,
            actuatorfrclimited: None,
            actuatorfrcrange: None,
            margin: None,
            body: None,
            user: Vec::new(),
        }
    }
}

impl MjcfJoint {
    /// Create a new hinge joint.
    #[must_use]
    pub fn hinge(name: impl Into<String>, axis: Vector3<f64>) -> Self {
        Self {
            name: name.into(),
            joint_type: Some(MjcfJointType::Hinge),
            axis: Some(axis),
            ..Default::default()
        }
    }

    /// Create a new slide joint.
    #[must_use]
    pub fn slide(name: impl Into<String>, axis: Vector3<f64>) -> Self {
        Self {
            name: name.into(),
            joint_type: Some(MjcfJointType::Slide),
            axis: Some(axis),
            ..Default::default()
        }
    }

    /// Set position limits.
    #[must_use]
    pub fn with_limits(mut self, lower: f64, upper: f64) -> Self {
        self.limited = Some(TfAuto::True);
        self.range = Some((lower, upper));
        self
    }

    /// Set damping.
    #[must_use]
    pub fn with_damping(mut self, damping: f64) -> Self {
        self.damping = Some(damping);
        self
    }
}

// ============================================================================
// Site (Marker)
// ============================================================================

/// A `<camera>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `OneCamera` reads it (`xml_native_reader.cc:1949-2005`). This
/// crate makes no camera (book L47's accepted-with-no-effect kinds; registry
/// `D-CAMERA`): it keeps what MuJoCo's compiler checks of one
/// (`mjCCamera::Compile`, `user_objects.cc:4087-4161`) and reads every other
/// attribute to drop it. A class's camera has no name, class or target.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfCamera {
    /// Its name; empty for none.
    pub name: String,
    /// Its `class`; `None` for its holder's `childclass`.
    pub class: Option<String>,
    /// The body it names as its `target`; an empty one is none.
    pub target: Option<String>,
    /// Its `euler`, one of the four alternative orientations, of which a
    /// document writes at most one.
    pub euler: Option<Vector3<f64>>,
    /// Its `axisangle`.
    pub axisangle: Option<Vector4<f64>>,
    /// Its `xyaxes`.
    pub xyaxes: Option<[f64; 6]>,
    /// Its `zaxis`.
    pub zaxis: Option<Vector3<f64>>,
    /// Its vertical field of view, in degrees.
    pub fovy: Option<f64>,
    /// Its `sensorsize`, each a `float` in MuJoCo.
    pub sensorsize: Option<[f64; 2]>,
    /// Its `resolution`, in pixels.
    pub resolution: Option<[i32; 2]>,
    /// Its `focal`, each a `float`.
    pub focal: Option<[f64; 2]>,
    /// Its `focalpixel`, each a `float`.
    pub focalpixel: Option<[f64; 2]>,
    /// Its `principal`, each a `float`.
    pub principal: Option<[f64; 2]>,
    /// Its `principalpixel`, each a `float`.
    pub principalpixel: Option<[f64; 2]>,
    /// Its `user` data. A class's does not reach the camera it applies to
    /// (measured on MuJoCo 3.5.0: the camera's user data stays zero).
    pub user: Option<Vec<f64>>,
}

impl MjcfCamera {
    /// This camera, or class's camera, with what it does not write taken from
    /// `inherited` (its class's, or the class's parent's): each value it
    /// writes kept, its alternative orientation over the inherited one as
    /// MuJoCo keeps one (`defaults::alternative_over`); its name,
    /// class, target and user data its own.
    #[must_use]
    pub fn over(&self, inherited: &Self) -> Self {
        let (euler, axisangle, xyaxes, zaxis) = crate::defaults::alternative_over(
            (self.euler, self.axisangle, self.xyaxes, self.zaxis),
            (
                inherited.euler,
                inherited.axisangle,
                inherited.xyaxes,
                inherited.zaxis,
            ),
        );
        Self {
            name: self.name.clone(),
            class: self.class.clone(),
            target: self.target.clone(),
            euler,
            axisangle,
            xyaxes,
            zaxis,
            fovy: self.fovy.or(inherited.fovy),
            sensorsize: self.sensorsize.or(inherited.sensorsize),
            resolution: self.resolution.or(inherited.resolution),
            focal: self.focal.or(inherited.focal),
            focalpixel: self.focalpixel.or(inherited.focalpixel),
            principal: self.principal.or(inherited.principal),
            principalpixel: self.principalpixel.or(inherited.principalpixel),
            user: self.user.clone(),
        }
    }
}

/// A `<light>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `OneLight` reads it (`xml_native_reader.cc:2008-2058`). This crate
/// makes no light (book L47's accepted-with-no-effect kinds; registry
/// `D-LIGHT`): it keeps what MuJoCo's compiler checks of one
/// (`mjCLight::Compile`, `user_objects.cc:4262-4282`) and reads every other
/// attribute to drop it. A class's light has no name, class, target or
/// texture.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfLight {
    /// Its name; empty for none.
    pub name: String,
    /// Its `class`; `None` for its holder's `childclass`.
    pub class: Option<String>,
    /// The body it names as its `target`; an empty one is none.
    pub target: Option<String>,
    /// The texture it names; an empty one is none.
    pub texture: Option<String>,
    /// Its direction.
    pub dir: Option<Vector3<f64>>,
}

impl MjcfLight {
    /// This light, or class's light, with what it does not write taken from
    /// `inherited`, as [`MjcfCamera::over`] takes a camera's.
    #[must_use]
    pub fn over(&self, inherited: &Self) -> Self {
        Self {
            name: self.name.clone(),
            class: self.class.clone(),
            target: self.target.clone(),
            texture: self.texture.clone(),
            dir: self.dir.or(inherited.dir),
        }
    }
}

/// The roles a material's textures fill, in MuJoCo 3.5.0's order
/// (`mjtTextureRole`, `mjmodel.h`): `user`, which no document names, then
/// `rgb`, a material's `texture`, and the roles a `<layer>` names
/// (`texrole_map`, `xml_native_reader.cc:621-632`).
pub const TEXTURE_ROLES: [&str; 10] = [
    "user",
    "rgb",
    "occlusion",
    "roughness",
    "metallic",
    "normal",
    "opacity",
    "emissive",
    "rgba",
    "orm",
];

/// A `<material>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `OneMaterial` reads it (`xml_native_reader.cc:1740-1785`), in
/// `<asset>` and in a `<default>`. This crate draws nothing (book L47's
/// accepted-with-no-effect kinds; registry `D-MATERIAL`): it keeps what
/// MuJoCo's compiler checks of one, its name and the textures it names, and
/// its colour, whose alpha a ray cast reads, and reads every other attribute
/// to drop it. A class's material has no name or class.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfMaterial {
    /// Its name; empty for none.
    pub name: String,
    /// Its `class`; `None` for the main class.
    pub class: Option<String>,
    /// The texture it names in each role, in MuJoCo's role order: its
    /// `texture` the `rgb` role's, each `<layer>` its `role`'s (the last of
    /// a role written); `None` where it writes none. An empty name names
    /// none.
    pub textures: [Option<String>; 10],
    /// Its `rgba`, each a `float`; `None` for MuJoCo's default, `1 1 1 1`.
    #[cfg_attr(feature = "serde", serde(default))]
    pub rgba: Option<[f64; 4]>,
}

impl MjcfMaterial {
    /// This material, or class's material, with the roles and colour it does
    /// not write taken from `inherited`, as MuJoCo makes a material from its class's
    /// and then reads it (`mjs_addMaterial`, `OneMaterial`).
    #[must_use]
    pub fn over(&self, inherited: &Self) -> Self {
        Self {
            name: self.name.clone(),
            class: self.class.clone(),
            textures: std::array::from_fn(|role| {
                self.textures[role]
                    .clone()
                    .or_else(|| inherited.textures[role].clone())
            }),
            rgba: self.rgba.or(inherited.rgba),
        }
    }
}

/// A `<texture>`'s `type` (`texture_map`, `xml_native_reader.cc:686-690`):
/// MuJoCo's default is a cube (`mjs_defaultTexture`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfTextureType {
    /// `2d`.
    TwoD,
    /// `cube`.
    #[default]
    Cube,
    /// `skybox`.
    Skybox,
}

/// A `<texture>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `mjXReader::Asset` reads it (`xml_native_reader.cc:3304-3378`).
/// This crate draws nothing (book L47's accepted-with-no-effect kinds;
/// registry `D-TEXTURE`): it keeps what MuJoCo's compiler checks of one,
/// its files' included (`mjCTexture::Compile`, `user_objects.cc:5339-5450`;
/// `builder::texture`), and reads every other attribute to drop it.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTexture {
    /// Its name; empty for none, where MuJoCo names it from its `file`.
    pub name: String,
    /// Its `type`.
    pub texture_type: MjcfTextureType,
    /// The file it is made from; `None` where it names none.
    pub file: Option<String>,
    /// The files a cube or skybox is made from, in MuJoCo's order:
    /// `fileright`, `fileleft`, `fileup`, `filedown`, `filefront`,
    /// `fileback`; `None` where it names none.
    pub cubefiles: [Option<String>; 6],
    /// Whether MuJoCo makes it (`builtin` other than `none`).
    pub builtin: bool,
    /// Its `width` in pixels (MuJoCo's default 0).
    pub width: i32,
    /// Its `height` in pixels (MuJoCo's default 0).
    pub height: i32,
    /// Its `nchannel` (MuJoCo's default 3).
    pub nchannel: i32,
    /// Its `content_type`; `None` where it writes none.
    pub content_type: Option<String>,
    /// Its `hflip`.
    pub hflip: bool,
    /// Its `vflip`.
    pub vflip: bool,
    /// Its `gridsize`, rows then columns (MuJoCo's default 1 1).
    pub gridsize: [i32; 2],
    /// Its `gridlayout` (MuJoCo's default twelve `.`).
    pub gridlayout: String,
}

impl Default for MjcfTexture {
    fn default() -> Self {
        Self {
            name: String::new(),
            texture_type: MjcfTextureType::default(),
            file: None,
            cubefiles: Default::default(),
            builtin: false,
            width: 0,
            height: 0,
            nchannel: 3,
            content_type: None,
            hflip: false,
            vflip: false,
            gridsize: [1, 1],
            gridlayout: ".".repeat(12),
        }
    }
}

/// Site from `<site>` element.
///
/// Sites are markers and attachment points: they make no contacts, but a
/// touch sensor's zone is its site's type, size and pose.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSite {
    /// Site name.
    pub name: String,
    /// Default class.
    pub class: Option<String>,
    /// Site type (sphere, capsule, ellipsoid, cylinder, box, sdf).
    pub site_type: Option<String>,
    /// Position relative to body frame.
    pub pos: Option<Vector3<f64>>,
    /// Orientation (quaternion: w x y z).
    pub quat: Option<Vector4<f64>>,
    /// Alternative orientation as euler angles.
    pub euler: Option<Vector3<f64>>,
    /// Alternative orientation as axis-angle (x, y, z, angle).
    pub axisangle: Option<Vector4<f64>>,
    /// Alternative orientation as two axes (x-axis 3 floats, y-axis 3 floats).
    pub xyaxes: Option<[f64; 6]>,
    /// Alternative orientation as z-axis (minimal rotation from Z).
    pub zaxis: Option<Vector3<f64>>,
    /// A segment (from x, y, z, to x, y, z) giving a capsule, cylinder,
    /// ellipsoid or box site its position, orientation and length.
    pub fromto: Option<[f64; 6]>,
    /// Size, read over its class's (a touch sensor's zone).
    pub size: Option<Prefix<3>>,
    /// RGBA color.
    pub rgba: Option<Vector4<f64>>,
    /// Visualization group (0–5). Default 0.
    pub group: Option<i32>,
    /// Material asset name (for rendering).
    pub material: Option<String>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
}

impl Default for MjcfSite {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            site_type: None,
            pos: None,
            quat: None,
            euler: None,
            axisangle: None,
            xyaxes: None,
            zaxis: None,
            fromto: None,
            size: None,
            rgba: None,
            group: None,
            material: None,
            user: Vec::new(),
        }
    }
}

// ============================================================================
// Equality Constraints
// ============================================================================

/// Connect (ball) equality constraint from `<connect>` element.
///
/// This constraint enforces that two attachment points (one on each body)
/// coincide in 3D space, acting like a ball-and-socket joint without any
/// rotational constraints. As MuJoCo 3.5.0's, it is written in one of two
/// forms: `body1` and `anchor` (and `body2`, else the world), or `site1` and
/// `site2`, whose positions are the two points.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfConnect {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// Name of the first body (the body form).
    pub body1: Option<String>,
    /// Name of the second body (the body form; the world when `None`).
    pub body2: Option<String>,
    /// Anchor point in body1's local frame (the body form).
    pub anchor: Option<Vector3<f64>>,
    /// Name of the first site (the site form).
    pub site1: Option<String>,
    /// Name of the second site (the site form).
    pub site2: Option<String>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    /// Controls constraint softness/stiffness.
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    /// Controls constraint dynamics.
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
}

impl Default for MjcfConnect {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            body1: None,
            body2: None,
            anchor: None,
            site1: None,
            site2: None,
            solimp: None,
            solref: None,
            active: None,
        }
    }
}

impl MjcfConnect {
    /// Create a new connect constraint between two bodies, anchored at
    /// body1's origin until [`with_anchor`](Self::with_anchor) sets it.
    #[must_use]
    pub fn new(body1: impl Into<String>, body2: impl Into<String>) -> Self {
        Self {
            body1: Some(body1.into()),
            body2: Some(body2.into()),
            anchor: Some(Vector3::zeros()),
            ..Default::default()
        }
    }

    /// Create a connect constraint to the world frame, anchored at body1's
    /// origin until [`with_anchor`](Self::with_anchor) sets it.
    #[must_use]
    pub fn to_world(body1: impl Into<String>) -> Self {
        Self {
            body1: Some(body1.into()),
            body2: None,
            anchor: Some(Vector3::zeros()),
            ..Default::default()
        }
    }

    /// Create a connect constraint between two sites (the site form).
    #[must_use]
    pub fn between_sites(site1: impl Into<String>, site2: impl Into<String>) -> Self {
        Self {
            site1: Some(site1.into()),
            site2: Some(site2.into()),
            ..Default::default()
        }
    }

    /// Set the anchor point in body1's frame.
    #[must_use]
    pub fn with_anchor(mut self, anchor: Vector3<f64>) -> Self {
        self.anchor = Some(anchor);
        self
    }

    /// Set the constraint name.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// Set solver reference parameters.
    #[must_use]
    pub fn with_solref(mut self, solref: [f64; 2]) -> Self {
        self.solref = Some(Prefix::full(solref));
        self
    }

    /// Set solver impedance parameters.
    #[must_use]
    pub fn with_solimp(mut self, solimp: [f64; 5]) -> Self {
        self.solimp = Some(Prefix::full(solimp));
        self
    }
}

/// A weld constraint from `<weld>` element.
///
/// Welds two bodies together with a fixed relative pose (position and orientation).
/// This creates a 6 DOF constraint locking both translation and rotation.
/// As MuJoCo 3.5.0's, it is written in one of two forms: `body1` (and
/// optionally `body2`, else the world, `anchor` and `relpose`), or `site1`
/// and `site2`, whose positions and orientations are held together.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfWeld {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// Name of the first body (the body form).
    pub body1: Option<String>,
    /// Name of the second body (the body form; the world when `None`).
    pub body2: Option<String>,
    /// Name of the first site (the site form).
    pub site1: Option<String>,
    /// Name of the second site (the site form).
    pub site2: Option<String>,
    /// Anchor point in body2's local frame, `eq_data[0..3]` (the body form);
    /// 0 where none is written, as MuJoCo's reader leaves it.
    pub anchor: Option<Vector3<f64>>,
    /// `relpose` as written, `eq_data[3..10]`: body1's anchor and the
    /// relative quaternion. A quaternion of all 0 has both computed at
    /// `qpos0`; any other is normalized and the position kept (`mj_setConst`,
    /// `engine_setconst.c:810-829`).
    pub relpose: Option<[f64; 7]>,
    /// `torquescale`, `eq_data[10]`: the scale of the orientation error
    /// against the position error; MuJoCo's default 1 where none is written.
    pub torquescale: Option<f64>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
}

impl Default for MjcfWeld {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            body1: None,
            body2: None,
            site1: None,
            site2: None,
            anchor: None,
            relpose: None,
            torquescale: None,
            solimp: None,
            solref: None,
            active: None,
        }
    }
}

impl MjcfWeld {
    /// Create a new weld constraint between two bodies.
    #[must_use]
    pub fn new(body1: impl Into<String>, body2: impl Into<String>) -> Self {
        Self {
            body1: Some(body1.into()),
            body2: Some(body2.into()),
            ..Default::default()
        }
    }

    /// Create a weld constraint to the world frame.
    #[must_use]
    pub fn to_world(body1: impl Into<String>) -> Self {
        Self {
            body1: Some(body1.into()),
            body2: None,
            ..Default::default()
        }
    }

    /// Create a weld constraint between two sites (the site form).
    #[must_use]
    pub fn between_sites(site1: impl Into<String>, site2: impl Into<String>) -> Self {
        Self {
            site1: Some(site1.into()),
            site2: Some(site2.into()),
            ..Default::default()
        }
    }

    /// Set the anchor point in body2's frame.
    #[must_use]
    pub fn with_anchor(mut self, anchor: Vector3<f64>) -> Self {
        self.anchor = Some(anchor);
        self
    }

    /// Set the relative pose [x, y, z, qw, qx, qy, qz].
    #[must_use]
    pub fn with_relpose(mut self, relpose: [f64; 7]) -> Self {
        self.relpose = Some(relpose);
        self
    }

    /// Set the constraint name.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// Set solver reference parameters.
    #[must_use]
    pub fn with_solref(mut self, solref: [f64; 2]) -> Self {
        self.solref = Some(Prefix::full(solref));
        self
    }

    /// Set solver impedance parameters.
    #[must_use]
    pub fn with_solimp(mut self, solimp: [f64; 5]) -> Self {
        self.solimp = Some(Prefix::full(solimp));
        self
    }
}

/// A joint equality constraint from `<joint>` element within `<equality>`.
///
/// Constrains a joint to maintain a specific position, or couples two joints
/// by a polynomial, each joint measured from its reference position:
/// `q1 − ref1 = polycoef\[0\] + polycoef\[1\]·(q2 − ref2) + …`
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfJointEquality {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// Name of the first (primary) joint.
    pub joint1: String,
    /// Name of the second joint (optional, for coupling).
    pub joint2: Option<String>,
    /// Polynomial coefficients for coupling: `q1 − ref1 = sum(polycoef\[i\] *
    /// (q2 − ref2)^i)`. Default is `[0, 1]`, a mimic.
    pub polycoef: Vec<f64>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
}

impl Default for MjcfJointEquality {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            joint1: String::new(),
            joint2: None,
            polycoef: vec![0.0, 1.0], // Default: a mimic
            solimp: None,
            solref: None,
            active: None,
        }
    }
}

impl MjcfJointEquality {
    /// Create a joint position lock constraint.
    #[must_use]
    pub fn lock(joint: impl Into<String>) -> Self {
        Self {
            joint1: joint.into(),
            joint2: None,
            polycoef: vec![0.0], // Lock at position 0
            ..Default::default()
        }
    }

    /// Create a joint position lock at a specific position.
    #[must_use]
    pub fn lock_at(joint: impl Into<String>, position: f64) -> Self {
        Self {
            joint1: joint.into(),
            joint2: None,
            polycoef: vec![position],
            ..Default::default()
        }
    }

    /// Create a mimic constraint (joint2 = joint1).
    #[must_use]
    pub fn mimic(joint1: impl Into<String>, joint2: impl Into<String>) -> Self {
        Self {
            joint1: joint1.into(),
            joint2: Some(joint2.into()),
            polycoef: vec![0.0, 1.0],
            ..Default::default()
        }
    }

    /// Create a gear constraint (joint2 = ratio * joint1).
    #[must_use]
    pub fn gear(joint1: impl Into<String>, joint2: impl Into<String>, ratio: f64) -> Self {
        Self {
            joint1: joint1.into(),
            joint2: Some(joint2.into()),
            polycoef: vec![0.0, ratio],
            ..Default::default()
        }
    }

    /// Set the constraint name.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// Set polynomial coefficients.
    #[must_use]
    pub fn with_polycoef(mut self, polycoef: Vec<f64>) -> Self {
        self.polycoef = polycoef;
        self
    }

    /// Set solver reference parameters.
    #[must_use]
    pub fn with_solref(mut self, solref: [f64; 2]) -> Self {
        self.solref = Some(Prefix::full(solref));
        self
    }

    /// Set solver impedance parameters.
    #[must_use]
    pub fn with_solimp(mut self, solimp: [f64; 5]) -> Self {
        self.solimp = Some(Prefix::full(solimp));
        self
    }
}

/// A distance constraint from `<distance>` element.
///
/// Maintains a fixed distance between two anchor points on different bodies.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfDistance {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// Name of the first geom (anchor derived from geom position).
    pub geom1: String,
    /// Name of the second geom (optional, defaults to world origin).
    pub geom2: Option<String>,
    /// Target distance between geom centers.
    pub distance: Option<f64>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
}

impl Default for MjcfDistance {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            geom1: String::new(),
            geom2: None,
            distance: None, // Computed from initial configuration
            solimp: None,
            solref: None,
            active: None,
        }
    }
}

impl MjcfDistance {
    /// Create a distance constraint between two geoms.
    #[must_use]
    pub fn new(geom1: impl Into<String>, geom2: impl Into<String>) -> Self {
        Self {
            geom1: geom1.into(),
            geom2: Some(geom2.into()),
            ..Default::default()
        }
    }

    /// Create a distance constraint from a geom to the world origin.
    #[must_use]
    pub fn to_world(geom1: impl Into<String>) -> Self {
        Self {
            geom1: geom1.into(),
            geom2: None,
            ..Default::default()
        }
    }

    /// Set the target distance.
    #[must_use]
    pub fn with_distance(mut self, distance: f64) -> Self {
        self.distance = Some(distance);
        self
    }

    /// Set the constraint name.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// Set solver reference parameters.
    #[must_use]
    pub fn with_solref(mut self, solref: [f64; 2]) -> Self {
        self.solref = Some(Prefix::full(solref));
        self
    }

    /// Set solver impedance parameters.
    #[must_use]
    pub fn with_solimp(mut self, solimp: [f64; 5]) -> Self {
        self.solimp = Some(Prefix::full(solimp));
        self
    }
}

/// A tendon equality constraint from `<tendon>` element within `<equality>`.
///
/// Constrains a tendon to its reference length, or couples two tendons
/// with a polynomial relationship: `(L1-L1_0) = data[0] + P(L2-L2_0)`.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTendonEquality {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// Name of the first (primary) tendon.
    pub tendon1: String,
    /// Name of the second tendon (optional, for coupling).
    pub tendon2: Option<String>,
    /// Polynomial coefficients: `[offset, c1, c2, c3, c4]`.
    /// Default is `[0, 1]` meaning equal deviation from reference (trailing zeros implicit).
    pub polycoef: Vec<f64>,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
}

impl Default for MjcfTendonEquality {
    fn default() -> Self {
        Self {
            name: None,
            class: None,
            tendon1: String::new(),
            tendon2: None,
            polycoef: vec![0.0, 1.0], // Default: equal deviation from reference
            solimp: None,
            solref: None,
            active: None,
        }
    }
}

impl MjcfTendonEquality {
    /// Create a tendon coupling constraint (both deviate equally from reference).
    #[must_use]
    pub fn couple(tendon1: impl Into<String>, tendon2: impl Into<String>) -> Self {
        Self {
            tendon1: tendon1.into(),
            tendon2: Some(tendon2.into()),
            polycoef: vec![0.0, 1.0],
            ..Default::default()
        }
    }

    /// Create a single-tendon constraint (lock to reference length + offset).
    #[must_use]
    pub fn lock(tendon: impl Into<String>, offset: f64) -> Self {
        Self {
            tendon1: tendon.into(),
            tendon2: None,
            polycoef: vec![offset],
            ..Default::default()
        }
    }

    /// Set the constraint name.
    #[must_use]
    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = Some(name.into());
        self
    }

    /// Set polynomial coefficients.
    #[must_use]
    pub fn with_polycoef(mut self, polycoef: Vec<f64>) -> Self {
        self.polycoef = polycoef;
        self
    }

    /// Set solver reference parameters.
    #[must_use]
    pub fn with_solref(mut self, solref: [f64; 2]) -> Self {
        self.solref = Some(Prefix::full(solref));
        self
    }

    /// Set solver impedance parameters.
    #[must_use]
    pub fn with_solimp(mut self, solimp: [f64; 5]) -> Self {
        self.solimp = Some(Prefix::full(solimp));
        self
    }
}

/// Discriminant for equality constraint document-order tracking.
///
/// Used by [`MjcfEquality::order`] to record the XML parse order of
/// constraints, so that `ModelBuilder::process_equality_constraints`
/// can reproduce MuJoCo's document-order semantics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum EqualityKind {
    /// Connect (ball-and-socket) constraint.
    Connect,
    /// Weld (6 DOF lock) constraint.
    Weld,
    /// Joint equality constraint.
    Joint,
    /// Distance constraint between geoms.
    Distance,
    /// Tendon equality constraint.
    Tendon,
    /// Flex equality constraint (MuJoCo's `mjEQ_FLEX`).
    Flex,
}

/// A flex equality constraint: `<equality><flex>`, each of the flex's edges
/// that is not rigid held at its rest length by one constraint row, as
/// MuJoCo 3.5.0's `mjEQ_FLEX` (`engine_core_constraint.c:616-643`), or
/// `<equality><flexvert>` (`vertices`).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfFlexEquality {
    /// Optional constraint name.
    pub name: Option<String>,
    /// Default class for inheriting parameters.
    pub class: Option<String>,
    /// The flex's name.
    pub flex: String,
    /// Solver impedance parameters [dmin, dmax, width, midpoint, power].
    pub solimp: Option<Prefix<5>>,
    /// Solver reference parameters [timeconst, dampratio] or [stiffness, damping].
    pub solref: Option<Prefix<2>>,
    /// Whether this constraint is active (None = not explicitly set).
    pub active: Option<bool>,
    /// Written as `<equality><flexvert>` (MuJoCo's `mjEQ_FLEXVERT`): checked
    /// as a flex equality is, then refused after the keyframes, a stated
    /// limitation (registry `D-FLEX-VERT-EQUALITY`).
    pub vertices: bool,
}

/// The equality a `<flexcomp>`'s `<edge equality="true">` asks for, or with
/// `vertices` its `<edge equality="vert">`, with its `<edge solref solimp>`
/// (`xml_native_reader.cc:2769-2775`).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfFlexcompEdgeEquality {
    /// Solver reference parameters: MuJoCo's default when `None`, whatever
    /// the document's `<default>` holds.
    pub solref: Option<Prefix<2>>,
    /// Solver impedance parameters, as `solref`.
    pub solimp: Option<Prefix<5>>,
    /// Asked for as `equality="vert"` (MuJoCo's `mjEQ_FLEXVERT`): made as an
    /// edge equality is, then refused after the keyframes, a stated
    /// limitation (registry `D-FLEX-VERT-EQUALITY`).
    pub vertices: bool,
}

/// Container for equality constraints from `<equality>` element.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfEquality {
    /// Connect (ball-and-socket) constraints.
    pub connects: Vec<MjcfConnect>,
    /// Weld (6 DOF lock) constraints.
    pub welds: Vec<MjcfWeld>,
    /// Joint equality constraints (position lock or coupling).
    pub joints: Vec<MjcfJointEquality>,
    /// Distance constraints between geoms.
    pub distances: Vec<MjcfDistance>,
    /// Tendon equality constraints.
    pub tendons: Vec<MjcfTendonEquality>,
    /// Flex equality constraints.
    pub flexes: Vec<MjcfFlexEquality>,
    /// Document order: `(kind, index_within_kind_vec)`.
    ///
    /// MuJoCo processes equality constraints in XML document order, not grouped
    /// by type. This vec records the insertion order so the model builder can
    /// reproduce that ordering. It names each equality of the lists above
    /// once: the model builder refuses an order naming one the lists do not
    /// hold, naming one twice, or leaving one out.
    pub order: Vec<(EqualityKind, usize)>,
}

impl MjcfEquality {
    /// Create a new empty equality constraint container.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Add a connect constraint.
    #[must_use]
    pub fn with_connect(mut self, connect: MjcfConnect) -> Self {
        let idx = self.connects.len();
        self.connects.push(connect);
        self.order.push((EqualityKind::Connect, idx));
        self
    }

    /// Add a weld constraint.
    #[must_use]
    pub fn with_weld(mut self, weld: MjcfWeld) -> Self {
        let idx = self.welds.len();
        self.welds.push(weld);
        self.order.push((EqualityKind::Weld, idx));
        self
    }

    /// Add a joint equality constraint.
    #[must_use]
    pub fn with_joint(mut self, joint: MjcfJointEquality) -> Self {
        let idx = self.joints.len();
        self.joints.push(joint);
        self.order.push((EqualityKind::Joint, idx));
        self
    }

    /// Add a distance constraint.
    #[must_use]
    pub fn with_distance(mut self, distance: MjcfDistance) -> Self {
        let idx = self.distances.len();
        self.distances.push(distance);
        self.order.push((EqualityKind::Distance, idx));
        self
    }

    /// Add a tendon equality constraint.
    #[must_use]
    pub fn with_tendon(mut self, tendon: MjcfTendonEquality) -> Self {
        let idx = self.tendons.len();
        self.tendons.push(tendon);
        self.order.push((EqualityKind::Tendon, idx));
        self
    }

    /// Add a flex equality constraint.
    #[must_use]
    pub fn with_flex(mut self, flex: MjcfFlexEquality) -> Self {
        let idx = self.flexes.len();
        self.flexes.push(flex);
        self.order.push((EqualityKind::Flex, idx));
        self
    }

    /// Check if there are any equality constraints.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.connects.is_empty()
            && self.welds.is_empty()
            && self.joints.is_empty()
            && self.distances.is_empty()
            && self.tendons.is_empty()
            && self.flexes.is_empty()
    }

    /// Get the total number of equality constraints.
    #[must_use]
    pub fn len(&self) -> usize {
        self.connects.len()
            + self.welds.len()
            + self.joints.len()
            + self.distances.len()
            + self.tendons.len()
            + self.flexes.len()
    }
}

// ============================================================================
// Frame
// ============================================================================

/// One element a body or a frame holds, as its `items` ([`MjcfBody::items`],
/// [`MjcfFrame::items`]) list them in the order the document writes them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfItem {
    /// The holder's next joint.
    Joint,
    /// Its next geom.
    Geom,
    /// Its next site.
    Site,
    /// Its next body.
    Body,
    /// Its next frame.
    Frame,
    /// Its next composite.
    Composite,
    /// Its next flexcomp: its bodies take its place.
    Flexcomp,
    /// Its next camera.
    Camera,
    /// Its next light.
    Light,
}

/// A coordinate frame transformation from `<frame>` element.
///
/// Frames provide local coordinate system offsets for child elements.
/// All children have their pos/quat interpreted relative to the frame,
/// not the parent body. Frames disappear during model building — their
/// transforms are composed into their children's positions/orientations.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfFrame {
    /// Optional name (not preserved in compiled model).
    pub name: Option<String>,
    /// Position offset relative to parent body/frame.
    pub pos: Vector3<f64>,
    /// Orientation quaternion (w, x, y, z).
    pub quat: Vector4<f64>,
    /// Alternative orientation as axis-angle (x, y, z, angle).
    pub axisangle: Option<Vector4<f64>>,
    /// Alternative orientation as euler angles.
    pub euler: Option<Vector3<f64>>,
    /// Alternative orientation as two axes (x-axis 3 floats, y-axis 3 floats).
    pub xyaxes: Option<[f64; 6]>,
    /// Alternative orientation as z-axis (minimal rotation from Z).
    pub zaxis: Option<Vector3<f64>>,
    /// Default class for child elements.
    pub childclass: Option<String>,
    /// Child bodies within this frame.
    #[cfg_attr(feature = "serde", serde(deserialize_with = "crate::stack::nested"))]
    pub bodies: Vec<MjcfBody>,
    /// Child geoms within this frame.
    pub geoms: Vec<MjcfGeom>,
    /// Child sites within this frame.
    pub sites: Vec<MjcfSite>,
    /// Nested child frames.
    #[cfg_attr(feature = "serde", serde(deserialize_with = "crate::stack::nested"))]
    pub frames: Vec<MjcfFrame>,
    /// Composites within this frame: each one's first body is one of the
    /// frame's bodies.
    pub composites: Vec<MjcfComposite>,
    /// Flexcomps within this frame: their bodies are the frame's body's, and
    /// the frame does not move them, as in MuJoCo.
    pub flexcomps: Vec<MjcfFlexcomp>,
    /// The classes written on its composites and flexcomps, in the order
    /// written ([`MjcfChildClass`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub child_classes: Vec<MjcfChildClass>,
    /// Its geoms, sites, bodies, frames, composites, flexcomps, cameras and
    /// lights in the order the document writes them, one entry each, as
    /// [`MjcfBody::items`] lists a
    /// body's: the frame's contents take its place among its holder's.
    pub items: Vec<MjcfItem>,
    /// Its cameras, in the order written (`items` orders them among its other
    /// elements): this crate makes no camera (book
    /// L47's accepted-with-no-effect kinds; registry `D-CAMERA`) and keeps
    /// what MuJoCo 3.5.0's compiler checks of each ([`MjcfCamera`]). A
    /// camera's target is resolved before `fusestatic` fuses a body
    /// (`user_model.cc:4245-4246`), so that it keeps a body one names.
    #[cfg_attr(feature = "serde", serde(default))]
    pub cameras: Vec<MjcfCamera>,
    /// Its lights, kept as its cameras are ([`MjcfLight`]; `D-LIGHT`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub lights: Vec<MjcfLight>,
}

impl Default for MjcfFrame {
    fn default() -> Self {
        Self {
            name: None,
            pos: Vector3::zeros(),
            quat: Vector4::new(1.0, 0.0, 0.0, 0.0),
            axisangle: None,
            euler: None,
            xyaxes: None,
            zaxis: None,
            childclass: None,
            bodies: Vec::new(),
            geoms: Vec::new(),
            sites: Vec::new(),
            frames: Vec::new(),
            composites: Vec::new(),
            flexcomps: Vec::new(),
            items: Vec::new(),
            cameras: Vec::new(),
            lights: Vec::new(),
            child_classes: Vec::new(),
        }
    }
}

/// A child of a body or a frame that a class changes nothing in, whose
/// `class` MuJoCo 3.5.0's reader looks up all the same
/// ([`MjcfChildClass`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfClassedChild {
    /// An `<inertial>`.
    Inertial,
    /// A `<freejoint>`.
    Freejoint,
    /// A `<composite>`.
    Composite,
    /// A `<flexcomp>`.
    Flexcomp,
    /// A body's `<plugin>`.
    Plugin,
}

/// The `class` written on a child of a body or a frame that a class changes
/// nothing in.
///
/// MuJoCo 3.5.0's reader looks up the class of every child it reads
/// (`mjXReader::GetClass`, `xml_native_reader.cc:3518`), refusing one no
/// `<default>` makes ("unknown default class name"; ledger L251). Its schema
/// takes no `class` on these, so a document writes one only in a frame's
/// subtree, which the schema does not check.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfChildClass {
    /// The child.
    pub child: MjcfClassedChild,
    /// The class it names.
    pub class: String,
    /// How many entries its holder's `items` ([`MjcfBody::items`],
    /// [`MjcfFrame::items`]) list before it: where the document writes it
    /// among them, as MuJoCo's reader meets it. A freejoint, a composite and
    /// a flexcomp are the entry at this index; an inertial and a plugin,
    /// which `items` does not list, come before it.
    #[cfg_attr(feature = "serde", serde(default))]
    pub item: usize,
}

// ============================================================================
// Composite
// ============================================================================

/// Composite type — only Cable is non-deprecated in MuJoCo 3.4.0.
/// Matches `mjtCompType` enum in `user_composite.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum CompositeType {
    /// Deprecated — use `<replicate>` instead.
    Particle,
    /// Deprecated — use `<flex>` instead.
    Grid,
    /// Deprecated — use `<composite type="cable">` instead.
    Rope,
    /// Deprecated — use `<flexcomp>` instead.
    Loop,
    /// Cable composite (the only non-deprecated type in MuJoCo 3.4.0).
    Cable,
    /// Deprecated — use `<shell>` instead.
    Cloth,
}

/// Curve shape for cable vertex generation.
/// Matches `mjtCompShape` enum in `user_composite.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum CompositeShape {
    /// `v[k] = ix * size[0] / (count[0]-1)`
    Line,
    /// `v[k] = size[1] * cos(PI * ix * size[2] / (count[0]-1))`
    Cos,
    /// `v[k] = size[1] * sin(PI * ix * size[2] / (count[0]-1))`
    Sin,
    /// `v[k] = 0`
    #[default]
    Zero,
}

/// Template joint for cable bodies (from `<joint kind="main">` child).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct CompositeJoint {
    /// Visualization group.
    pub group: Option<i32>,
    /// Spring stiffness.
    pub stiffness: Option<f64>,
    /// Damping coefficient.
    pub damping: Option<f64>,
    /// Armature (rotor inertia).
    pub armature: Option<f64>,
    /// Friction loss.
    pub frictionloss: Option<f64>,
    /// Whether position limits are enabled.
    pub limited: Option<TfAuto>,
    /// Position limit range [lower, upper].
    pub range: Option<[f64; 2]>,
    /// Solver reference of the joint's limit, given to every cable joint.
    #[cfg_attr(feature = "serde", serde(default))]
    pub solreflimit: Option<Prefix<2>>,
    /// Solver impedance of the joint's limit, given to every cable joint.
    #[cfg_attr(feature = "serde", serde(default))]
    pub solimplimit: Option<Prefix<5>>,
    /// Solver reference of the joint's friction loss, given to every cable joint.
    #[cfg_attr(feature = "serde", serde(default))]
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance of the joint's friction loss, given to every cable joint.
    #[cfg_attr(feature = "serde", serde(default))]
    pub solimpfriction: Option<Prefix<5>>,
    /// Limit activation margin, given to every cable joint.
    #[cfg_attr(feature = "serde", serde(default))]
    pub margin: Option<f64>,
    /// The joint's `type` as written. `MakeCable` sets each cable joint's
    /// own type (`user_composite.cc:421`); MuJoCo 3.5.0 pads a short
    /// keyframe's `qpos` by this one (fix-diff FA-1).
    #[cfg_attr(feature = "serde", serde(default))]
    pub joint_type: Option<MjcfJointType>,
}

/// Template for a cable's boundary sites (from `<site>` child), the four
/// attributes MuJoCo reads onto its composite default's site.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct CompositeSite {
    /// Size, written over MuJoCo's 0.005 for each, element-wise.
    pub size: [f64; 3],
    /// Visualization group (none: MuJoCo's composite default, 3).
    pub group: Option<i32>,
    /// Material asset name.
    pub material: Option<String>,
    /// RGBA color.
    pub rgba: Option<[f64; 4]>,
}

/// Template geom for cable bodies (from `<geom>` child).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct CompositeGeom {
    /// Geom type (cylinder, capsule, or box for cables).
    pub geom_type: MjcfGeomType,
    /// Size parameters.
    pub size: [f64; 3],
    /// RGBA color.
    pub rgba: Option<[f64; 4]>,
    /// Collision type bitmask.
    pub contype: Option<i32>,
    /// Collision affinity bitmask.
    pub conaffinity: Option<i32>,
    /// Contact dimensionality.
    pub condim: Option<i32>,
    /// Visualization group.
    pub group: Option<i32>,
    /// Friction coefficients [sliding, torsional, rolling].
    pub friction: Option<Prefix<3>>,
    /// Explicit mass.
    pub mass: Option<f64>,
    /// Density for mass computation (kg/m³).
    pub density: Option<f64>,
    /// Solver mixing weight.
    pub solmix: Option<f64>,
    /// Solver reference parameters for contacts [timeconst, dampratio].
    pub solref: Option<Prefix<2>>,
    /// Solver impedance parameters for contacts.
    pub solimp: Option<Prefix<5>>,
    /// Contact margin.
    pub margin: Option<f64>,
    /// Contact gap.
    pub gap: Option<f64>,
    /// Material asset name.
    pub material: Option<String>,
    /// Contact priority.
    pub priority: Option<i32>,
}

/// Parsed `<composite>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfComposite {
    /// Name prefix for generated elements.
    pub prefix: String,
    /// Composite type.
    pub comp_type: CompositeType,
    /// Element count per axis. Cable requires `[N, 1, 1]` with `N >= 2`.
    pub count: [i32; 3],
    /// Position offset for first body.
    pub offset: [f64; 3],
    /// Orientation quaternion `[w, x, y, z]`.
    pub quat: [f64; 4],
    /// Initial joint mode for first body: `"ball"` (default), `"free"`, `"none"`.
    pub initial: String,
    /// Curve shape per axis for vertex generation.
    pub curve: [CompositeShape; 3],
    /// Size parameters: `[total_length, amplitude, frequency]`.
    pub size: [f64; 3],
    /// User-specified vertex positions (alternative to curve generation).
    /// Flat array of `[x,y,z, x,y,z, ...]`.
    pub uservert: Vec<f64>,
    /// Template joint (from `<joint kind="main">` child).
    pub joint: Option<CompositeJoint>,
    /// Template geom (from `<geom>` child).
    pub geom: Option<CompositeGeom>,
    /// Template for the boundary sites (from `<site>` child).
    pub site: Option<CompositeSite>,
    /// The material of its first `<skin>`, which MuJoCo 3.5.0 gives the skin
    /// it makes for a cable of boxes (`mjCComposite::MakeSkin2`,
    /// `user_composite.cc:476-487`); `None` where it writes none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub skin_material: Option<String>,
}

// ============================================================================
// Flexcomp
// ============================================================================

/// A `<flexcomp>`'s `type` (MuJoCo 3.5.0's `fcomp_map`,
/// `xml_native_reader.cc:889-901`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum FlexcompType {
    /// A grid of points, of the flexcomp's dim (`grid`, the default).
    #[default]
    Grid,
    /// A box's surface, with a centre point in dim 3 (`box`).
    Box,
    /// A box's surface projected onto a cylinder (`cylinder`).
    Cylinder,
    /// A box's surface projected onto an ellipsoid (`ellipsoid`).
    Ellipsoid,
    /// A dim-2 grid (`square`).
    Square,
    /// A dim-2 grid projected onto a disc (`disc`).
    Disc,
    /// A dim-1 loop (`circle`).
    Circle,
    /// A mesh file's vertices and faces (`mesh`).
    Mesh,
    /// A gmsh file's nodes and elements (`gmsh`).
    Gmsh,
    /// The points and elements the flexcomp writes (`direct`).
    Direct,
}

impl FlexcompType {
    /// Its MJCF word.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Grid => "grid",
            Self::Box => "box",
            Self::Cylinder => "cylinder",
            Self::Ellipsoid => "ellipsoid",
            Self::Square => "square",
            Self::Disc => "disc",
            Self::Circle => "circle",
            Self::Mesh => "mesh",
            Self::Gmsh => "gmsh",
            Self::Direct => "direct",
        }
    }
}

/// A `<flexcomp>`'s `dof` (MuJoCo 3.5.0's `fdof_map`,
/// `xml_native_reader.cc:904-910`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum FlexcompDof {
    /// Three slides along x, y and z per vertex body (`full`, the default).
    #[default]
    Full,
    /// One slide per vertex body, along its position (`radial`).
    Radial,
    /// Eight node bodies, interpolated (`trilinear`).
    Trilinear,
    /// Twenty-seven node bodies, interpolated (`quadratic`).
    Quadratic,
}

/// A `<flexcomp>`'s `<pin>` elements, each attribute's values in the order
/// the document writes them (MuJoCo appends every `<pin>`'s to one list per
/// attribute, `xml_native_reader.cc:2822-2845`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfFlexcompPins {
    /// Point ids (`id`).
    pub id: Vec<i32>,
    /// Point id ranges, two per range, both ends pinned (`range`).
    pub range: Vec<i32>,
    /// Grid coordinates, dim per point (`grid`).
    pub grid: Vec<i32>,
    /// Grid coordinate ranges, 2·dim per range (`gridrange`).
    pub gridrange: Vec<i32>,
}

/// A `<flexcomp>` written in a body, a frame or the world body.
///
/// MuJoCo 3.5.0's generator of a flex and of the bodies of its points
/// (`mjCFlexcomp`, `user_flexcomp.cc`), as its reader holds it
/// (`OneFlexcomp`, `xml_native_reader.cc:2702-2858`). The loader makes it
/// where it is written, among its holder's elements
/// ([`MjcfItem::Flexcomp`]): a body named `<name>_<i>` for each point not
/// pinned, a child of the body holding the flexcomp, and the flex.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfFlexcomp {
    /// Its name, which MuJoCo's reader requires: its flex's, and its vertex
    /// bodies' prefix.
    pub name: String,
    /// Its type.
    pub kind: FlexcompType,
    /// Points per axis (MuJoCo's default 10 10 10).
    pub count: [i32; 3],
    /// Spacing per axis (default 0.02 each).
    pub spacing: [f64; 3],
    /// Scale per axis, applied to a direct, mesh or gmsh type's points
    /// (default 1 1 1).
    pub scale: [f64; 3],
    /// Total mass (default 1): each vertex body takes `mass / npnt`, `npnt`
    /// counting the pinned points.
    pub mass: f64,
    /// Inertia box (default 0.005): each vertex body's inertia about each
    /// axis is its mass · 2 · inertiabox² / 3.
    pub inertiabox: f64,
    /// A mesh or gmsh type's file.
    pub file: Option<String>,
    /// A mesh type's `origin`.
    pub origin: Option<[f64; 3]>,
    /// The points' position in the holding body's frame.
    pub pos: Vector3<f64>,
    /// The points' orientation (w, x, y, z) as written, not made unit:
    /// MuJoCo turns the points by it as written (`mjuu_rotVecQuat`).
    pub quat: Vector4<f64>,
    /// Alternative orientation as axis-angle.
    pub axisangle: Option<Vector4<f64>>,
    /// Alternative orientation as euler angles.
    pub euler: Option<Vector3<f64>>,
    /// Alternative orientation as x and y axes.
    pub xyaxes: Option<[f64; 6]>,
    /// Alternative orientation as the z axis.
    pub zaxis: Option<Vector3<f64>>,
    /// Every point on the holding body (`rigid`).
    pub rigid: bool,
    /// A direct type's points, x, y and z each.
    pub point: Vec<f64>,
    /// A direct type's elements, dim + 1 point ids each.
    pub element: Vec<i32>,
    /// Its flex's texture coordinates (`texcoord`), read as floats: the made
    /// flex's where its mesh file gives none, counted as MuJoCo's compiler
    /// counts them (`builder::flexcomp`), and not kept in the model (registry
    /// `D-FLEX-VISUAL`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub texcoord: Option<Vec<f64>>,
    /// Its vertex dofs.
    pub dof: FlexcompDof,
    /// Its pins.
    pub pins: MjcfFlexcompPins,
    /// Its `dim` as written (default 2), checked when it is made.
    pub dim: i32,
    /// Its flex's own values (its `radius`, `rgba`, `flatskin` and `group`,
    /// and its `<contact>`, `<elasticity>` and `<edge>`): MuJoCo's flex defaults where they are
    /// not written, never a class's (MuJoCo makes the flex from a
    /// default-constructed class, `xml_native_reader.cc:2707`).
    pub flex: MjcfFlex,
    /// Whether it holds a `<plugin>`.
    pub plugin: bool,
    /// The class its vertex bodies' joints and spheres take: the body
    /// holding it's, set when the classes are applied (a frame around the
    /// flexcomp gives it none, as in MuJoCo). It has no `class` attribute.
    pub class: Option<String>,
}

impl Default for MjcfFlexcomp {
    fn default() -> Self {
        Self {
            name: String::new(),
            kind: FlexcompType::Grid,
            count: [10; 3],
            spacing: [0.02; 3],
            scale: [1.0; 3],
            mass: 1.0,
            inertiabox: 0.005,
            file: None,
            origin: None,
            pos: Vector3::zeros(),
            quat: Vector4::new(1.0, 0.0, 0.0, 0.0),
            axisangle: None,
            euler: None,
            xyaxes: None,
            zaxis: None,
            rigid: false,
            point: Vec::new(),
            element: Vec::new(),
            texcoord: None,
            dof: FlexcompDof::Full,
            pins: MjcfFlexcompPins::default(),
            dim: 2,
            flex: MjcfFlex::default(),
            plugin: false,
            class: None,
        }
    }
}

// ============================================================================
// Body
// ============================================================================

/// A body from `<body>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfBody {
    /// Body name.
    pub name: String,
    /// Position relative to parent body frame.
    pub pos: Vector3<f64>,
    /// Orientation (quaternion: w x y z).
    pub quat: Vector4<f64>,
    /// Alternative orientation as axis-angle.
    pub axisangle: Option<Vector4<f64>>,
    /// Alternative orientation as euler angles (xyz).
    pub euler: Option<Vector3<f64>>,
    /// Alternative orientation as x and y axes.
    pub xyaxes: Option<[f64; 6]>,
    /// Alternative orientation as the z axis.
    pub zaxis: Option<Vector3<f64>>,
    /// This body's pose as written in the `<frame>` or body holding it (its
    /// position, its orientation resolved and made unit, w x y z), kept where
    /// frame expansion composes another pose into `pos` and `quat`. MuJoCo
    /// 3.5.0 copies this pose into the inertial frame of a
    /// body that neither an `<inertial>` nor a selected geom gives one
    /// (`user_objects.cc:2442-2446`), before the frame composes into the
    /// body's pose (`:2474`) and before it fuses static bodies
    /// (`user_model.cc:4932-4937`). `None` as read.
    pub pose_as_written: Option<(Vector3<f64>, Vector4<f64>)>,
    /// This body's `quat` as written (w x y z; identity where none is
    /// written, an alternative too), kept where frame expansion composes
    /// another orientation into `quat`: MuJoCo 3.5.0 pads a keyframe's
    /// short `mquat` with it (`ExpandKeyframe`, `user_model.cc:4785-4797`).
    /// `None` as read.
    #[cfg_attr(feature = "serde", serde(default))]
    pub quat_as_written: Option<Vector4<f64>>,
    /// Its cameras, in the order written (`items` orders them among its other
    /// elements): this crate makes no camera (book
    /// L47's accepted-with-no-effect kinds; registry `D-CAMERA`) and keeps
    /// what MuJoCo 3.5.0's compiler checks of each ([`MjcfCamera`]). A
    /// camera's target is resolved before `fusestatic` fuses a body
    /// (`user_model.cc:4245-4246`), so that it keeps a body one names.
    #[cfg_attr(feature = "serde", serde(default))]
    pub cameras: Vec<MjcfCamera>,
    /// Its lights, kept as its cameras are ([`MjcfLight`]; `D-LIGHT`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub lights: Vec<MjcfLight>,
    /// Explicit inertial properties.
    pub inertial: Option<MjcfInertial>,
    /// Joints attached to this body.
    pub joints: Vec<MjcfJoint>,
    /// Geoms attached to this body.
    pub geoms: Vec<MjcfGeom>,
    /// Sites attached to this body.
    pub sites: Vec<MjcfSite>,
    /// Frames within this body (expanded during model building).
    #[cfg_attr(feature = "serde", serde(deserialize_with = "crate::stack::nested"))]
    pub frames: Vec<MjcfFrame>,
    /// Composite elements to be expanded during builder phase.
    pub composites: Vec<MjcfComposite>,
    /// Flexcomps, each made during the builder phase into bodies that take
    /// its place among this body's children.
    pub flexcomps: Vec<MjcfFlexcomp>,
    /// Child bodies.
    #[cfg_attr(feature = "serde", serde(deserialize_with = "crate::stack::nested"))]
    pub children: Vec<MjcfBody>,
    /// Its joints, geoms, sites, child bodies, frames, composites, flexcomps,
    /// cameras and lights in the order the document writes them, one entry
    /// each: the k-th
    /// [`MjcfItem::Geom`] is `geoms[k]`, and so on. MuJoCo 3.5.0 numbers a
    /// body's elements as it reads them, so the builder puts a frame's
    /// contents and a composite's bodies where the frame or composite is
    /// written. An entry past the end of its list is skipped; an element no
    /// entry reaches comes after the listed ones, each list in its own order,
    /// a frame's contents and then a composite's bodies last, so a body built
    /// in code with no entries keeps each list's order.
    pub items: Vec<MjcfItem>,
    /// Parent body name (set during flattening).
    pub parent: Option<String>,
    /// Default class for child elements (geoms, joints, sites).
    pub childclass: Option<String>,
    /// Whether this body is a mocap (kinematic input) body.
    #[cfg_attr(feature = "serde", serde(default))]
    pub mocap: bool,
    /// Sleep policy override for this body's kinematic tree ("auto"|"allowed"|"never"|"init").
    pub sleep: Option<String>,
    /// Gravity compensation factor (0=none, 1=full, >1=over-compensate, <0=amplify gravity).
    pub gravcomp: Option<f64>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
    /// Plugin reference (passive force plugin on this body). §66.
    pub plugin: Option<MjcfPluginRef>,
    /// The classes written on its inertials, freejoints, composites,
    /// flexcomps and plugin, in the order written ([`MjcfChildClass`]).
    #[cfg_attr(feature = "serde", serde(default))]
    pub child_classes: Vec<MjcfChildClass>,
}

impl Default for MjcfBody {
    fn default() -> Self {
        Self {
            name: String::new(),
            pos: Vector3::zeros(),
            quat: Vector4::new(1.0, 0.0, 0.0, 0.0),
            axisangle: None,
            euler: None,
            xyaxes: None,
            zaxis: None,
            pose_as_written: None,
            quat_as_written: None,
            cameras: Vec::new(),
            lights: Vec::new(),
            inertial: None,
            joints: Vec::new(),
            geoms: Vec::new(),
            sites: Vec::new(),
            frames: Vec::new(),
            composites: Vec::new(),
            flexcomps: Vec::new(),
            children: Vec::new(),
            items: Vec::new(),
            parent: None,
            childclass: None,
            mocap: false,
            sleep: None,
            gravcomp: None,
            user: Vec::new(),
            plugin: None,
            child_classes: Vec::new(),
        }
    }
}

impl MjcfBody {
    /// Create a new body with a name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Default::default()
        }
    }

    /// Set position.
    #[must_use]
    pub fn with_pos(mut self, x: f64, y: f64, z: f64) -> Self {
        self.pos = Vector3::new(x, y, z);
        self
    }

    /// Add a geom.
    #[must_use]
    pub fn with_geom(mut self, geom: MjcfGeom) -> Self {
        self.geoms.push(geom);
        self
    }

    /// Add a joint.
    #[must_use]
    pub fn with_joint(mut self, joint: MjcfJoint) -> Self {
        self.joints.push(joint);
        self
    }

    /// Add a child body.
    #[must_use]
    pub fn with_child(mut self, child: MjcfBody) -> Self {
        self.children.push(child);
        self
    }

    /// The body's orientation from its quaternion or alternative, as the
    /// builder resolves it with `compiler` (MuJoCo 3.5.0's
    /// `ResolveOrientation`), before any frame or fusion composes it.
    ///
    /// # Errors
    ///
    /// An alternative MuJoCo refuses as too small to make unit, or an
    /// euler beside an `eulerseq` with a letter other than x, y, z, X, Y, Z.
    pub fn rotation(&self, compiler: &MjcfCompiler) -> crate::error::Result<UnitQuaternion<f64>> {
        crate::builder::orientation::resolve_orientation(
            self.quat,
            self.euler,
            self.axisangle,
            self.xyaxes,
            self.zaxis,
            compiler,
        )
        .map_err(|e| e.on("body"))
    }

    /// Get position as Point3.
    #[must_use]
    pub fn position(&self) -> Point3<f64> {
        Point3::from(self.pos)
    }
}

// ============================================================================
// Actuator Types
// ============================================================================

/// Actuator type from MJCF.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfActuatorType {
    /// Direct force/torque motor.
    Motor,
    /// Position servo (PD control).
    Position,
    /// Velocity servo.
    Velocity,
    /// General actuator with custom dynamics.
    General,
    /// Muscle actuator (Hill-type muscle model).
    Muscle,
    /// Cylinder (pneumatic/hydraulic actuator).
    Cylinder,
    /// Damper (passive damping).
    Damper,
    /// Adhesion actuator (controllable adhesion force).
    Adhesion,
    /// Integrated-velocity servo: a position servo whose reference is its
    /// activation, the integral of its control (MuJoCo's
    /// `mjs_setToIntVelocity`).
    IntVelocity,
}

impl MjcfActuatorType {
    /// Parse actuator type from element name.
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "motor" => Some(Self::Motor),
            "position" => Some(Self::Position),
            "velocity" => Some(Self::Velocity),
            "general" => Some(Self::General),
            "muscle" => Some(Self::Muscle),
            "cylinder" => Some(Self::Cylinder),
            "damper" => Some(Self::Damper),
            "adhesion" => Some(Self::Adhesion),
            "intvelocity" => Some(Self::IntVelocity),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Motor => "motor",
            Self::Position => "position",
            Self::Velocity => "velocity",
            Self::General => "general",
            Self::Muscle => "muscle",
            Self::Cylinder => "cylinder",
            Self::Damper => "damper",
            Self::Adhesion => "adhesion",
            Self::IntVelocity => "intvelocity",
        }
    }
}

/// Actuator from `<actuator>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfActuator {
    /// Actuator name.
    pub name: String,
    /// Default class.
    pub class: Option<String>,
    /// Actuator type.
    pub actuator_type: MjcfActuatorType,
    /// Target joint name.
    pub joint: Option<String>,
    /// Target site name (for site actuators).
    pub site: Option<String>,
    /// Target tendon name.
    pub tendon: Option<String>,
    /// Target body name (for adhesion actuators).
    pub body: Option<String>,
    /// Reference site name (for site transmissions with Cartesian control).
    pub refsite: Option<String>,
    /// Target joint name for parent-frame transmission.
    /// Maps to `ActuatorTransmission::JointInParent`.
    /// For hinge/slide joints, behaviorally identical to `joint`.
    pub jointinparent: Option<String>,
    /// Crank site name for slider-crank transmission.
    /// When specified, `slidersite` must also be present.
    pub cranksite: Option<String>,
    /// Slider site name for slider-crank transmission.
    /// Required when `cranksite` is specified.
    pub slidersite: Option<String>,
    /// Rod length connecting crank pin to slider pin (meters).
    /// Required positive when slider-crank is used.
    /// MuJoCo validates `cranklength > 0` at compile time.
    pub cranklength: Option<f64>,
    /// Gear ratio (6D: [tx ty tz rx ry rz]).
    pub gear: Option<Prefix<6>>,
    /// Control range [lower, upper].
    pub ctrlrange: Option<(f64, f64)>,
    /// Force range [lower, upper].
    pub forcerange: Option<(f64, f64)>,
    /// Whether control is clamped to range; `None` as `Auto` ([`TfAuto`]).
    pub ctrllimited: Option<TfAuto>,
    /// Whether force is clamped to range; `None` as `Auto` ([`TfAuto`]).
    pub forcelimited: Option<TfAuto>,
    /// Position gain (for position and intvelocity actuators). `None`
    /// means not written (MuJoCo's 1).
    pub kp: Option<f64>,
    /// Velocity gain. `None` means use actuator-type default.
    pub kv: Option<f64>,
    /// Damping ratio for position actuators. When specified, `compute_actuator_params`
    /// converts it to kv at model compile time using reflected inertia:
    /// `kv = dampratio * 2 * sqrt(kp * reflected_mass)`.
    /// Mutually exclusive with explicit kv. `None` means not specified.
    pub dampratio: Option<f64>,
    /// A position or intvelocity servo's range, as this fraction of its
    /// joint's or tendon's range about the middle of that range: its
    /// `ctrlrange` (position) or `actrange` (intvelocity) when positive.
    /// `None` means not specified (MuJoCo's 0: no range taken).
    pub inheritrange: Option<f64>,
    /// Visualization group (0–5).
    pub group: Option<i32>,
    /// Whether activation is clamped to actrange; `None` as `Auto`
    /// ([`TfAuto`]).
    pub actlimited: Option<TfAuto>,
    /// Activation clamping range [lower, upper].
    pub actrange: Option<(f64, f64)>,
    /// If true, activation dynamics are applied early (before constraint).
    pub actearly: Option<bool>,
    /// Length range for the actuator.
    pub lengthrange: Option<(f64, f64)>,
    /// History buffer sample count. MuJoCo: `nsample` (int, default 0).
    pub nsample: Option<i32>,
    /// Interpolation method keyword. MuJoCo: `interp` ("zoh"/"linear"/"cubic").
    pub interp: Option<String>,
    /// Time delay in seconds. MuJoCo: `delay` (double, default 0.0).
    pub delay: Option<f64>,

    // ========================================================================
    // Cylinder-specific attributes
    // ========================================================================
    /// Cylinder cross-sectional area (m²), its gain. `None` means not
    /// written (MuJoCo's 1).
    pub area: Option<f64>,
    /// Cylinder diameter (m). Alternative to area; takes precedence if set.
    pub diameter: Option<f64>,
    /// Activation dynamics time constant (s). `None` means use actuator-type default.
    pub timeconst: Option<f64>,
    /// Bias parameters [prm0, prm1, prm2] for cylinder. `None` means not
    /// written (MuJoCo's 0 0 0).
    pub bias: Option<[f64; 3]>,

    // ========================================================================
    // Muscle-specific attributes
    // ========================================================================
    // Each `None` means not written: MuJoCo's default, given beside each.
    /// Activation/deactivation time constants [act, deact] for muscle (0.01, 0.04).
    pub muscle_timeconst: Option<(f64, f64)>,
    /// Operating length range [lower, upper] in L0 units for muscle (0.75, 1.05).
    pub range: Option<(f64, f64)>,
    /// Peak active force (N); negative, computed when the model is made (-1).
    pub force: Option<f64>,
    /// Force scaling factor for muscle (200).
    pub scale: Option<f64>,
    /// Lower FLV curve position (L0 units) (0.5).
    pub lmin: Option<f64>,
    /// Upper FLV curve position (L0 units) (1.6).
    pub lmax: Option<f64>,
    /// Shortening velocity limit (L0/second) (1.5).
    pub vmax: Option<f64>,
    /// Passive force at lmax (relative to peak force) (1.3).
    pub fpmax: Option<f64>,
    /// Active force at lengthening (relative to peak force) (1.2).
    pub fvmax: Option<f64>,
    /// The smooth switching time of the activation, `dynprm[2]`: a muscle
    /// element's own (MuJoCo's default schema gives a class's none).
    pub tausmooth: Option<f64>,

    // ========================================================================
    // Adhesion-specific attributes
    // ========================================================================
    /// Gain in force units for adhesion (total force = control × gain).
    /// `None` means not written (MuJoCo's 1).
    pub gain: Option<f64>,

    // ========================================================================
    // <general>-specific attributes
    // ========================================================================
    // Written by a <general>, in a class or not; on any other kind they are
    // refused (MuJoCo's schema gives them to a <general> alone), but a
    // class's reach every kind the class serves.
    /// Gain type: "fixed", "affine", "muscle".
    /// None means use default (Fixed).
    pub gaintype: Option<String>,
    /// Bias type: "none", "affine", "muscle".
    /// None means use default (None/no bias).
    pub biastype: Option<String>,
    /// Dynamics type: "none", "integrator", "filter", "filterexact", "muscle".
    /// None means use default (None/direct).
    pub dyntype: Option<String>,
    /// Gain parameters, up to nine (MuJoCo's `exact = false`): those not
    /// written keep the class's, else MuJoCo's default [1, 0, ..., 0]; a
    /// tenth is read and refused unless it is zero (D-GAINPRM-10).
    pub gainprm: Option<Prefix<9>>,
    /// Bias parameters, up to nine, as `gainprm` (MuJoCo's default
    /// [0, ..., 0]).
    pub biasprm: Option<Prefix<9>>,
    /// Dynamics parameters, up to ten (MuJoCo's `exact = false`): those not
    /// written keep the class's, else MuJoCo's default [1, 0, ..., 0].
    pub dynprm: Option<Prefix<10>>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
}

impl Default for MjcfActuator {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            actuator_type: MjcfActuatorType::Motor,
            joint: None,
            site: None,
            tendon: None,
            body: None,
            refsite: None,
            jointinparent: None,
            cranksite: None,
            slidersite: None,
            cranklength: None,
            gear: None,
            ctrlrange: None,
            forcerange: None,
            ctrllimited: None,
            forcelimited: None,
            kp: None,
            kv: None,
            dampratio: None,
            inheritrange: None,
            group: None,
            actlimited: None,
            actrange: None,
            actearly: None,
            lengthrange: None,
            nsample: None,
            interp: None,
            delay: None,
            area: None,
            diameter: None,
            timeconst: None,
            bias: None,
            muscle_timeconst: None,
            range: None,
            force: None,
            scale: None,
            lmin: None,
            lmax: None,
            vmax: None,
            fpmax: None,
            fvmax: None,
            tausmooth: None,
            gain: None,
            // <general>-specific defaults (all None = use MuJoCo defaults in model builder)
            gaintype: None,
            biastype: None,
            dyntype: None,
            gainprm: None,
            biasprm: None,
            dynprm: None,
            user: Vec::new(),
        }
    }
}

impl MjcfActuator {
    /// Create a motor actuator for a joint.
    #[must_use]
    pub fn motor(name: impl Into<String>, joint: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Motor,
            joint: Some(joint.into()),
            ..Default::default()
        }
    }

    /// Create a position servo for a joint.
    #[must_use]
    pub fn position(name: impl Into<String>, joint: impl Into<String>, kp: f64) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Position,
            joint: Some(joint.into()),
            kp: Some(kp),
            ..Default::default()
        }
    }

    /// Create a velocity servo for a joint.
    #[must_use]
    pub fn velocity(name: impl Into<String>, joint: impl Into<String>, kv: f64) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Velocity,
            joint: Some(joint.into()),
            kv: Some(kv),
            ..Default::default()
        }
    }

    /// Create a cylinder (pneumatic/hydraulic) actuator for a joint.
    #[must_use]
    pub fn cylinder(name: impl Into<String>, joint: impl Into<String>, area: f64) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Cylinder,
            joint: Some(joint.into()),
            area: Some(area),
            timeconst: Some(1.0),
            ..Default::default()
        }
    }

    /// Create a damper actuator for a joint.
    #[must_use]
    pub fn damper(name: impl Into<String>, joint: impl Into<String>, kv: f64) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Damper,
            joint: Some(joint.into()),
            kv: Some(kv),
            ..Default::default()
        }
    }

    /// Create a muscle actuator for a joint.
    #[must_use]
    pub fn muscle(name: impl Into<String>, joint: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Muscle,
            joint: Some(joint.into()),
            ..Default::default()
        }
    }

    /// Create an adhesion actuator for a body.
    #[must_use]
    pub fn adhesion(name: impl Into<String>, body: impl Into<String>, gain: f64) -> Self {
        Self {
            name: name.into(),
            actuator_type: MjcfActuatorType::Adhesion,
            body: Some(body.into()),
            gain: Some(gain),
            ..Default::default()
        }
    }
}

// ============================================================================
// Tendon Types
// ============================================================================

/// Tendon type from MJCF.
///
/// MuJoCo supports both spatial (point-to-point) and fixed-path tendons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfTendonType {
    /// Spatial tendon (point-to-point through sites).
    #[default]
    Spatial,
    /// Fixed tendon (linear combination of joint positions).
    Fixed,
}

impl MjcfTendonType {
    /// Parse tendon type from element name.
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "spatial" => Some(Self::Spatial),
            "fixed" => Some(Self::Fixed),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Spatial => "spatial",
            Self::Fixed => "fixed",
        }
    }
}

/// A tendon from `<tendon>` element.
///
/// A single element in a spatial tendon path, preserving MJCF ordering.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum SpatialPathElement {
    /// Via-point: tendon passes through this site.
    Site {
        /// Site name reference.
        site: String,
    },
    /// Wrapping surface: tendon wraps around this geom (sphere or cylinder only).
    /// `sidesite` determines which side of the geometry the tendon wraps around,
    /// preventing discontinuous jumps when multiple wrapping solutions exist.
    Geom {
        /// Wrapping geom name reference.
        geom: String,
        /// Optional sidesite for wrapping side disambiguation.
        sidesite: Option<String>,
    },
    /// Pulley: scales subsequent path length and Jacobian contributions by
    /// 1/divisor until the next pulley element or end of tendon.
    Pulley {
        /// Pulley divisor (must be positive).
        divisor: f64,
    },
}

/// MuJoCo tendon specification.
///
/// Tendons connect multiple joints or sites and apply forces based on their
/// length. Used for modeling cables, tendons, or force transmission mechanisms.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTendon {
    /// Tendon name.
    pub name: String,
    /// Default class.
    pub class: Option<String>,
    /// Tendon type.
    pub tendon_type: MjcfTendonType,
    /// Range limits [lower, upper] for tendon length.
    pub range: Option<(f64, f64)>,
    /// Whether range limits are enabled; `None` as `Auto` ([`TfAuto`]).
    pub limited: Option<TfAuto>,
    /// Whether the actuator force on the tendon is limited; `None` as
    /// `False`, MuJoCo 3.5.0's tendon default (`mjs_defaultTendon` sets
    /// none).
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrclimited: Option<TfAuto>,
    /// The actuator force range [lower, upper].
    #[cfg_attr(feature = "serde", serde(default))]
    pub actuatorfrcrange: Option<(f64, f64)>,
    /// Stiffness coefficient.
    pub stiffness: Option<f64>,
    /// Damping coefficient.
    pub damping: Option<f64>,
    /// Armature, an inertia along the tendon (MuJoCo's `tendon_armature`; 0
    /// unwritten). Read on the element only: MuJoCo's `<default>` schema has
    /// none, and the schema check refuses a class's.
    pub armature: Option<f64>,
    /// Friction loss.
    pub frictionloss: Option<f64>,
    /// Tendon width for visualization.
    pub width: Option<f64>,
    /// RGBA color for visualization.
    pub rgba: Option<Vector4<f64>>,
    /// Visualization group (0–5). Default 0.
    pub group: Option<i32>,
    /// Solver reference parameters for tendon limits [timeconst, dampratio].
    pub solref_limit: Option<Prefix<2>>,
    /// Solver impedance parameters for tendon limits [d0, d_width, width, midpoint, power].
    pub solimp_limit: Option<Prefix<5>>,
    /// Solver reference parameters for friction loss [timeconst, dampratio].
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance parameters for friction loss [d0, d_width, width, midpoint, power].
    pub solimpfriction: Option<Prefix<5>>,
    /// Contact margin for tendon limits.
    pub margin: Option<f64>,
    /// Material asset name (for rendering).
    pub material: Option<String>,
    /// Spring rest length pair (low, high) for deadband spring.
    /// `None` = auto-compute from tendon length at qpos0 (see S3 divergence note).
    /// Single value in MJCF → both elements equal (no deadband).
    /// When low < high, force is zero within [low, high].
    pub springlength: Option<(f64, f64)>,
    /// Ordered path elements for spatial tendons (sites, wrapping geoms, pulleys).
    pub path_elements: Vec<SpatialPathElement>,
    /// Joint coefficients for fixed tendons: (joint_name, coefficient).
    pub joints: Vec<(String, f64)>,
    /// Per-element user data from `user="..."` attribute.
    pub user: Vec<f64>,
}

impl Default for MjcfTendon {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            tendon_type: MjcfTendonType::default(),
            range: None,
            limited: None,
            actuatorfrclimited: None,
            actuatorfrcrange: None,
            stiffness: None,
            damping: None,
            armature: None,
            frictionloss: None,
            width: None,
            rgba: None,
            group: None,
            solref_limit: None,
            solimp_limit: None,
            solreffriction: None,
            solimpfriction: None,
            margin: None,
            material: None,
            springlength: None,
            path_elements: Vec::new(),
            joints: Vec::new(),
            user: Vec::new(),
        }
    }
}

impl MjcfTendon {
    /// Create a new spatial tendon.
    #[must_use]
    pub fn spatial(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            tendon_type: MjcfTendonType::Spatial,
            ..Default::default()
        }
    }

    /// Create a new fixed tendon.
    #[must_use]
    pub fn fixed(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            tendon_type: MjcfTendonType::Fixed,
            ..Default::default()
        }
    }

    /// Add a site path element to a spatial tendon.
    #[must_use]
    pub fn with_site(mut self, site: impl Into<String>) -> Self {
        self.path_elements
            .push(SpatialPathElement::Site { site: site.into() });
        self
    }

    /// Add a joint with coefficient to a fixed tendon.
    #[must_use]
    pub fn with_joint(mut self, joint: impl Into<String>, coef: f64) -> Self {
        self.joints.push((joint.into(), coef));
        self
    }

    /// Set tendon stiffness.
    #[must_use]
    pub fn with_stiffness(mut self, stiffness: f64) -> Self {
        self.stiffness = Some(stiffness);
        self
    }

    /// Set tendon damping.
    #[must_use]
    pub fn with_damping(mut self, damping: f64) -> Self {
        self.damping = Some(damping);
        self
    }

    /// Set range limits.
    #[must_use]
    pub fn with_limits(mut self, lower: f64, upper: f64) -> Self {
        self.limited = Some(TfAuto::True);
        self.range = Some((lower, upper));
        self
    }

    /// Add a wrapping geom path element to a spatial tendon.
    #[must_use]
    pub fn with_wrapping_geom(mut self, geom: impl Into<String>) -> Self {
        self.path_elements.push(SpatialPathElement::Geom {
            geom: geom.into(),
            sidesite: None,
        });
        self
    }

    /// Add a wrapping geom path element with sidesite to a spatial tendon.
    #[must_use]
    pub fn with_wrapping_geom_sidesite(
        mut self,
        geom: impl Into<String>,
        sidesite: impl Into<String>,
    ) -> Self {
        self.path_elements.push(SpatialPathElement::Geom {
            geom: geom.into(),
            sidesite: Some(sidesite.into()),
        });
        self
    }

    /// Add a pulley path element to a spatial tendon.
    #[must_use]
    pub fn with_pulley(mut self, divisor: f64) -> Self {
        self.path_elements
            .push(SpatialPathElement::Pulley { divisor });
        self
    }
}

// ============================================================================
// Sensor Types
// ============================================================================

/// Sensor type from MJCF.
///
/// MuJoCo supports many sensor types that measure different quantities.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum MjcfSensorType {
    // Position sensors
    /// Joint position sensor.
    #[default]
    Jointpos,
    /// Tendon length sensor.
    Tendonpos,
    /// Actuator position sensor.
    Actuatorpos,
    /// Ball joint quaternion sensor.
    Ballquat,
    /// Frame position sensor.
    Framepos,
    /// Frame orientation quaternion sensor.
    Framequat,
    /// Frame x-axis sensor.
    Framexaxis,
    /// Frame y-axis sensor.
    Frameyaxis,
    /// Frame z-axis sensor.
    Framezaxis,

    // Velocity sensors
    /// Joint velocity sensor.
    Jointvel,
    /// Tendon velocity sensor.
    Tendonvel,
    /// Actuator velocity sensor.
    Actuatorvel,
    /// Ball joint angular velocity sensor.
    Ballangvel,
    /// Frame linear velocity sensor.
    Framelinvel,
    /// Frame angular velocity sensor.
    Frameangvel,

    // Force sensors
    /// Actuator force sensor.
    Actuatorfrc,
    /// Joint limit force sensor.
    Jointlimitfrc,
    /// Tendon limit force sensor.
    Tendonlimitfrc,
    /// Contact force sensor.
    Touch,
    /// Force sensor (measures force on a site).
    Force,
    /// Torque sensor (measures torque on a site).
    Torque,

    // Acceleration sensors
    /// Accelerometer.
    Accelerometer,
    /// Gyroscope.
    Gyro,
    /// Velocimeter (linear velocity, 3D).
    Velocimeter,
    /// Magnetometer (magnetic field, 3D).
    Magnetometer,
    /// Rangefinder (distance to nearest surface, 1D).
    Rangefinder,
    /// Subtree center of mass (3D).
    Subtreecom,
    /// Subtree linear velocity/momentum (3D).
    Subtreelinvel,
    /// Subtree angular momentum (3D).
    Subtreeangmom,
    /// Frame linear acceleration (3D).
    Framelinacc,
    /// Frame angular acceleration (3D).
    Frameangacc,

    // New sensors (Phase 6 Spec C)
    /// Clock sensor (simulation time, 1D). MJCF element: `<clock>`.
    Clock,
    /// Joint actuator force sensor (1D). MJCF element: `<jointactuatorfrc>`.
    Jointactuatorfrc,
    /// Tendon actuator force sensor (1D). MJCF element: `<tendonactuatorfrc>`.
    Tendonactuatorfrc,
    /// Geom distance sensor (1D). MJCF element: `<distance>`.
    Distance,
    /// Surface normal between geoms (3D). MJCF element: `<normal>`.
    Normal,
    /// From-to points between geoms (6D). MJCF element: `<fromto>`.
    Fromto,

    // User-defined sensors
    /// User-defined sensor.
    User,
}

impl MjcfSensorType {
    /// Parse sensor type from element name.
    pub fn from_str(s: &str) -> Option<Self> {
        match s {
            "jointpos" => Some(Self::Jointpos),
            "tendonpos" => Some(Self::Tendonpos),
            "actuatorpos" => Some(Self::Actuatorpos),
            "ballquat" => Some(Self::Ballquat),
            "framepos" => Some(Self::Framepos),
            "framequat" => Some(Self::Framequat),
            "framexaxis" => Some(Self::Framexaxis),
            "frameyaxis" => Some(Self::Frameyaxis),
            "framezaxis" => Some(Self::Framezaxis),
            "jointvel" => Some(Self::Jointvel),
            "tendonvel" => Some(Self::Tendonvel),
            "actuatorvel" => Some(Self::Actuatorvel),
            "ballangvel" => Some(Self::Ballangvel),
            "framelinvel" => Some(Self::Framelinvel),
            "frameangvel" => Some(Self::Frameangvel),
            "actuatorfrc" => Some(Self::Actuatorfrc),
            "jointlimitfrc" => Some(Self::Jointlimitfrc),
            "tendonlimitfrc" => Some(Self::Tendonlimitfrc),
            "touch" => Some(Self::Touch),
            "force" => Some(Self::Force),
            "torque" => Some(Self::Torque),
            "accelerometer" => Some(Self::Accelerometer),
            "gyro" => Some(Self::Gyro),
            "velocimeter" => Some(Self::Velocimeter),
            "magnetometer" => Some(Self::Magnetometer),
            "rangefinder" => Some(Self::Rangefinder),
            "subtreecom" => Some(Self::Subtreecom),
            "subtreelinvel" => Some(Self::Subtreelinvel),
            "subtreeangmom" => Some(Self::Subtreeangmom),
            "framelinacc" => Some(Self::Framelinacc),
            "frameangacc" => Some(Self::Frameangacc),
            "clock" => Some(Self::Clock),
            "jointactuatorfrc" => Some(Self::Jointactuatorfrc),
            "tendonactuatorfrc" => Some(Self::Tendonactuatorfrc),
            "distance" => Some(Self::Distance),
            "normal" => Some(Self::Normal),
            "fromto" => Some(Self::Fromto),
            "user" => Some(Self::User),
            _ => None,
        }
    }

    /// Get the MJCF string representation.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Jointpos => "jointpos",
            Self::Tendonpos => "tendonpos",
            Self::Actuatorpos => "actuatorpos",
            Self::Ballquat => "ballquat",
            Self::Framepos => "framepos",
            Self::Framequat => "framequat",
            Self::Framexaxis => "framexaxis",
            Self::Frameyaxis => "frameyaxis",
            Self::Framezaxis => "framezaxis",
            Self::Jointvel => "jointvel",
            Self::Tendonvel => "tendonvel",
            Self::Actuatorvel => "actuatorvel",
            Self::Ballangvel => "ballangvel",
            Self::Framelinvel => "framelinvel",
            Self::Frameangvel => "frameangvel",
            Self::Actuatorfrc => "actuatorfrc",
            Self::Jointlimitfrc => "jointlimitfrc",
            Self::Tendonlimitfrc => "tendonlimitfrc",
            Self::Touch => "touch",
            Self::Force => "force",
            Self::Torque => "torque",
            Self::Accelerometer => "accelerometer",
            Self::Gyro => "gyro",
            Self::Velocimeter => "velocimeter",
            Self::Magnetometer => "magnetometer",
            Self::Rangefinder => "rangefinder",
            Self::Subtreecom => "subtreecom",
            Self::Subtreelinvel => "subtreelinvel",
            Self::Subtreeangmom => "subtreeangmom",
            Self::Framelinacc => "framelinacc",
            Self::Frameangacc => "frameangacc",
            Self::Clock => "clock",
            Self::Jointactuatorfrc => "jointactuatorfrc",
            Self::Tendonactuatorfrc => "tendonactuatorfrc",
            Self::Distance => "distance",
            Self::Normal => "normal",
            Self::Fromto => "fromto",
            Self::User => "user",
        }
    }

    /// Get the dimensionality of this sensor's output.
    #[must_use]
    #[allow(clippy::match_same_arms)] // Keep arms separate for documentation clarity
    pub fn dim(self) -> usize {
        match self {
            Self::Jointpos
            | Self::Tendonpos
            | Self::Actuatorpos
            | Self::Jointvel
            | Self::Tendonvel
            | Self::Actuatorvel
            | Self::Actuatorfrc
            | Self::Jointlimitfrc
            | Self::Tendonlimitfrc
            | Self::Touch
            | Self::Rangefinder
            | Self::Clock
            | Self::Jointactuatorfrc
            | Self::Tendonactuatorfrc
            | Self::Distance => 1,

            Self::Framepos
            | Self::Framexaxis
            | Self::Frameyaxis
            | Self::Framezaxis
            | Self::Framelinvel
            | Self::Frameangvel
            | Self::Framelinacc
            | Self::Frameangacc
            | Self::Ballangvel
            | Self::Force
            | Self::Torque
            | Self::Accelerometer
            | Self::Gyro
            | Self::Velocimeter
            | Self::Magnetometer
            | Self::Subtreecom
            | Self::Subtreelinvel
            | Self::Subtreeangmom
            | Self::Normal => 3,

            Self::Ballquat | Self::Framequat => 4,

            Self::Fromto => 6,

            // A user sensor's is its own `dim` (`MjcfSensor::dim`), required:
            // the type alone gives none.
            Self::User => 0,
        }
    }
}

/// A sensor from `<sensor>` element.
///
/// MuJoCo sensors measure various quantities during simulation and
/// can add noise to simulate real sensor behavior.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSensor {
    /// Sensor name.
    pub name: String,
    /// Default class.
    pub class: Option<String>,
    /// Sensor type.
    pub sensor_type: MjcfSensorType,
    /// Target object name (joint, site, body, etc. depending on type).
    pub objname: Option<String>,
    /// The object's type: a frame or user sensor's `objtype` as written
    /// ("site", "body", "xbody", "geom", "camera", …), or `camera` for a
    /// rangefinder written with a `camera` (the parser's).
    pub objtype: Option<String>,
    /// Reference object type string from MJCF `reftype` attribute.
    pub reftype: Option<String>,
    /// Reference object name from MJCF `refname` attribute.
    pub refname: Option<String>,
    /// Noise standard deviation. `None` means not written (0).
    pub noise: Option<f64>,
    /// The sensor's `cutoff` as written, which sim-core applies as MuJoCo
    /// 3.5.0's `apply_cutoff` does (`engine_sensor.c:64-90`). `None` means not
    /// written (0).
    pub cutoff: Option<f64>,
    /// User-defined data fields.
    pub user: Vec<f64>,
    /// First geom name (for distance/normal/fromto sensors).
    pub geom1: Option<String>,
    /// Second geom name (for distance/normal/fromto sensors).
    pub geom2: Option<String>,
    /// First body name (for distance/normal/fromto sensors).
    pub body1: Option<String>,
    /// Second body name (for distance/normal/fromto sensors).
    pub body2: Option<String>,
    /// Number of history samples. MuJoCo: `mjsSensor_::nsample`.
    /// Default: None (builder treats as 0).
    pub nsample: Option<i32>,
    /// Interpolation keyword. MuJoCo: `mjsSensor_::interp`.
    /// Valid: "zoh", "linear", "cubic" (case-sensitive lowercase only).
    pub interp: Option<String>,
    /// Time delay in seconds. MuJoCo: `mjsSensor_::delay`.
    /// Default: None (builder treats as 0.0).
    pub delay: Option<f64>,
    /// Sampling interval as `(period, phase)` in seconds, as MuJoCo 3.5.0
    /// reads `interval="period [phase]"` (`mjsSensor_::interval`, the phase 0
    /// when one value is written). `None` means not written (`(0, 0)`).
    pub interval: Option<(f64, f64)>,
    /// A user sensor's number of values (required on `<user>`, 0 or more).
    pub dim: Option<i32>,
    /// A user sensor's stage keyword (MuJoCo's `needstage`: `pos`, `vel` or
    /// `acc`, the default; `none` is not supported).
    pub needstage: Option<String>,
    /// A user sensor's data kind keyword (MuJoCo's `datatype`: only `real`,
    /// the default, is supported).
    pub datatype: Option<String>,
}

impl Default for MjcfSensor {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: None,
            sensor_type: MjcfSensorType::default(),
            objname: None,
            objtype: None,
            reftype: None,
            refname: None,
            noise: None,
            cutoff: None,
            user: Vec::new(),
            geom1: None,
            geom2: None,
            body1: None,
            body2: None,
            nsample: None,
            interp: None,
            delay: None,
            interval: None,
            dim: None,
            needstage: None,
            datatype: None,
        }
    }
}

impl MjcfSensor {
    /// Create a joint position sensor.
    #[must_use]
    pub fn jointpos(name: impl Into<String>, joint: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            sensor_type: MjcfSensorType::Jointpos,
            objname: Some(joint.into()),
            ..Default::default()
        }
    }

    /// Create a joint velocity sensor.
    #[must_use]
    pub fn jointvel(name: impl Into<String>, joint: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            sensor_type: MjcfSensorType::Jointvel,
            objname: Some(joint.into()),
            ..Default::default()
        }
    }

    /// Create an accelerometer sensor.
    #[must_use]
    pub fn accelerometer(name: impl Into<String>, site: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            sensor_type: MjcfSensorType::Accelerometer,
            objname: Some(site.into()),
            ..Default::default()
        }
    }

    /// Create a gyroscope sensor.
    #[must_use]
    pub fn gyro(name: impl Into<String>, site: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            sensor_type: MjcfSensorType::Gyro,
            objname: Some(site.into()),
            ..Default::default()
        }
    }

    /// Set noise standard deviation.
    #[must_use]
    pub fn with_noise(mut self, noise: f64) -> Self {
        self.noise = Some(noise);
        self
    }

    /// Set the cutoff.
    #[must_use]
    pub fn with_cutoff(mut self, cutoff: f64) -> Self {
        self.cutoff = Some(cutoff);
        self
    }

    /// Set user data.
    #[must_use]
    pub fn with_user(mut self, user: Vec<f64>) -> Self {
        self.user = user;
        self
    }

    /// Set history sample count.
    #[must_use]
    pub fn with_nsample(mut self, nsample: i32) -> Self {
        self.nsample = Some(nsample);
        self
    }

    /// Set interpolation type keyword ("zoh", "linear", "cubic").
    #[must_use]
    pub fn with_interp(mut self, interp: impl Into<String>) -> Self {
        self.interp = Some(interp.into());
        self
    }

    /// Set time delay in seconds.
    #[must_use]
    pub fn with_delay(mut self, delay: f64) -> Self {
        self.delay = Some(delay);
        self
    }

    /// Set the sampling interval: its period and phase, in seconds.
    #[must_use]
    pub fn with_interval(mut self, period: f64, phase: f64) -> Self {
        self.interval = Some((period, phase));
        self
    }

    /// Get the output dimensionality of this sensor: a user sensor's own
    /// `dim` (0 when it is unwritten or negative, which the build refuses),
    /// else its type's.
    #[must_use]
    pub fn dim(&self) -> usize {
        if self.sensor_type == MjcfSensorType::User {
            self.dim.and_then(|d| usize::try_from(d).ok()).unwrap_or(0)
        } else {
            self.sensor_type.dim()
        }
    }
}

// ============================================================================
// Skinned Mesh
// ============================================================================

/// A bone reference within a skin element.
///
/// MuJoCo `<skin>` elements contain `<bone>` children that reference bodies
/// in the kinematic tree. Each bone has a bind pose that defines the
/// initial transform at which vertex weights were assigned, and the skin's
/// vertices it moves with their weights.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSkinBone {
    /// Name of the body this bone references.
    pub body: String,
    /// Bind position in the body's local frame.
    pub bindpos: Vector3<f64>,
    /// Bind orientation as quaternion (w, x, y, z).
    pub bindquat: Vector4<f64>,
    /// The skin's vertices it moves (`vertid`), as written.
    #[cfg_attr(feature = "serde", serde(default))]
    pub vertid: Vec<i32>,
    /// The weight of each (`vertweight`), each read as a `float`.
    #[cfg_attr(feature = "serde", serde(default))]
    pub vertweight: Vec<f64>,
}

impl Default for MjcfSkinBone {
    fn default() -> Self {
        Self {
            body: String::new(),
            bindpos: Vector3::zeros(),
            bindquat: Vector4::new(1.0, 0.0, 0.0, 0.0), // Identity quaternion
            vertid: Vec::new(),
            vertweight: Vec::new(),
        }
    }
}

impl MjcfSkinBone {
    /// Create a new skin bone referencing a body.
    #[must_use]
    pub fn new(body: impl Into<String>) -> Self {
        Self {
            body: body.into(),
            ..Default::default()
        }
    }

    /// Set the bind position.
    #[must_use]
    pub fn with_bindpos(mut self, pos: Vector3<f64>) -> Self {
        self.bindpos = pos;
        self
    }

    /// Set the bind orientation.
    #[must_use]
    pub fn with_bindquat(mut self, quat: Vector4<f64>) -> Self {
        self.bindquat = quat;
        self
    }

    /// Get bind orientation as `UnitQuaternion`.
    #[must_use]
    pub fn bind_rotation(&self) -> UnitQuaternion<f64> {
        let q = nalgebra::Quaternion::new(
            self.bindquat[0],
            self.bindquat[1],
            self.bindquat[2],
            self.bindquat[3],
        );
        UnitQuaternion::from_quaternion(q)
    }
}

/// A skinned mesh from `<skin>` element, in `<asset>` or `<deformable>`.
///
/// MuJoCo `<skin>` elements define visual meshes that are deformed based on
/// body poses. The skin contains bones (body references), each naming the
/// vertices it moves and their weights. Read as MuJoCo 3.5.0's `OneSkin`
/// reads it (`xml_native_reader.cc:1648-1735`); this crate draws nothing
/// (book L47's accepted-with-no-effect kinds; registry `D-SKIN`): it keeps
/// what MuJoCo's compiler checks of a skin, and reads its `.skn` file as the
/// skin is checked (`builder::skin`).
///
/// # Example MJCF
///
/// ```xml
/// <skin name="body_skin" material="skin_material" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2">
///     <bone body="torso" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1" vertweight="1 0.5"/>
///     <bone body="upper_arm" bindpos="0.2 0 0" bindquat="1 0 0 0" vertid="1 2" vertweight="0.5 1"/>
/// </skin>
/// ```
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfSkin {
    /// Skin name.
    pub name: String,
    /// The `.skn` file it is made from, as written; `None` where it names
    /// none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub file: Option<String>,
    /// Material name for rendering (optional).
    pub material: Option<String>,
    /// Bones (body references) that influence this skin.
    pub bones: Vec<MjcfSkinBone>,
    /// Embedded vertex positions (if not using mesh asset).
    /// Format: flat array of xyz coordinates.
    pub vertex_positions: Option<Vec<f64>>,
    /// Its texture coordinates (`texcoord`), two a vertex.
    #[cfg_attr(feature = "serde", serde(default))]
    pub texcoord: Option<Vec<f64>>,
    /// Embedded face data (if not using mesh asset).
    /// Format: flat array of vertex indices (triangles), as written: MuJoCo
    /// checks none of them.
    pub faces: Option<Vec<i32>>,
    /// RGBA color for visualization.
    pub rgba: Vector4<f64>,
    /// Whether skinning is enabled.
    pub inflate: f64,
    /// Whether a cable of boxes made it, as MuJoCo 3.5.0 makes one for each
    /// (`mjCComposite::MakeSkin2`, named the composite's prefix and `Skin`,
    /// with the material of its first `<skin>`): MuJoCo makes its data, so
    /// only its name, its bones' bodies and its material are checked here. A
    /// skin built with this set skips the checks of its data.
    #[cfg_attr(feature = "serde", serde(default))]
    pub from_cable: bool,
}

impl Default for MjcfSkin {
    fn default() -> Self {
        Self {
            name: String::new(),
            file: None,
            material: None,
            bones: Vec::new(),
            vertex_positions: None,
            texcoord: None,
            faces: None,
            rgba: Vector4::new(0.5, 0.5, 0.5, 1.0),
            inflate: 0.0,
            from_cable: false,
        }
    }
}

impl MjcfSkin {
    /// Create a new skin with a name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Default::default()
        }
    }

    /// Set the material reference.
    #[must_use]
    pub fn with_material(mut self, material: impl Into<String>) -> Self {
        self.material = Some(material.into());
        self
    }

    /// Add a bone to the skin.
    #[must_use]
    pub fn with_bone(mut self, bone: MjcfSkinBone) -> Self {
        self.bones.push(bone);
        self
    }

    /// Check if this skin has embedded geometry.
    #[must_use]
    pub fn has_embedded_geometry(&self) -> bool {
        self.vertex_positions.is_some()
    }

    /// Get the number of bones.
    #[must_use]
    pub fn num_bones(&self) -> usize {
        self.bones.len()
    }

    /// Get embedded vertices as Point3 array.
    #[must_use]
    pub fn vertices_as_points(&self) -> Vec<Point3<f64>> {
        self.vertex_positions.as_ref().map_or_else(Vec::new, |v| {
            v.chunks_exact(3)
                .map(|c| Point3::new(c[0], c[1], c[2]))
                .collect()
        })
    }
}

// ============================================================================
// Contact
// ============================================================================

/// Parsed `<contact><pair>` element.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfContactPair {
    /// Identifier for this pair.
    pub name: Option<String>,
    /// Defaults class (inherits `<default><pair .../>`).
    pub class: Option<String>,
    /// First geom, by name: "" where `geom1` is written "" or not written,
    /// which binds the last unnamed geom, as MuJoCo 3.5.0's compiler binds it
    /// except under `fusestatic` (registry D-FUSESTATIC-PAIR-GEOM).
    pub geom1: String,
    /// Second geom, by name, as `geom1`.
    pub geom2: String,
    /// Contact dimensionality (1, 3, 4, 6).
    pub condim: Option<i32>,
    /// 5-element friction: [tan1, tan2, torsional, roll1, roll2].
    pub friction: Option<Prefix<5>>,
    /// Solver reference (normal direction).
    pub solref: Option<Prefix<2>>,
    /// Solver reference (friction directions).
    pub solreffriction: Option<Prefix<2>>,
    /// Solver impedance.
    pub solimp: Option<Prefix<5>>,
    /// Distance threshold for contact activation.
    pub margin: Option<f64>,
    /// Contact included if distance < margin - gap.
    pub gap: Option<f64>,
}

/// Parsed `<contact><exclude>` element.
#[derive(Debug, Clone, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfContactExclude {
    /// Identifier for this exclusion.
    pub name: Option<String>,
    /// First body (by name).
    pub body1: String,
    /// Second body (by name).
    pub body2: String,
}

/// Parsed `<contact>` element (grouping container).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfContact {
    /// Explicit contact pairs.
    pub pairs: Vec<MjcfContactPair>,
    /// Body-pair exclusions.
    pub excludes: Vec<MjcfContactExclude>,
}

// ============================================================================
// Keyframe
// ============================================================================

/// A single MJCF `<key>` element within `<keyframe>`.
///
/// All state fields are optional — `None` means "use model default" (qpos0
/// for qpos, zeros for qvel/act/ctrl, body_pos/body_quat for mocap). The
/// `name` field uses an empty string for unnamed keyframes.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfKeyframe {
    /// Keyframe name from MJCF `name` attribute. Empty string if unnamed.
    pub name: String,
    /// None means "use model default (qpos0)".
    pub qpos: Option<Vec<f64>>,
    /// None means "use model default (zeros)".
    pub qvel: Option<Vec<f64>>,
    /// None means "use model default (zeros)".
    pub act: Option<Vec<f64>>,
    /// None means "use model default (zeros)".
    pub ctrl: Option<Vec<f64>>,
    /// None means "use model default (body_pos for each mocap body)".
    pub mpos: Option<Vec<f64>>,
    /// None means "use model default (body_quat for each mocap body)".
    pub mquat: Option<Vec<f64>>,
    /// Simulation time for this keyframe. Default: 0.0.
    pub time: f64,
}

impl Default for MjcfKeyframe {
    fn default() -> Self {
        Self {
            name: String::new(),
            qpos: None,
            qvel: None,
            act: None,
            ctrl: None,
            mpos: None,
            mquat: None,
            time: 0.0,
        }
    }
}

// ============================================================================
// Model
// ============================================================================

/// A flex's `elastic2d` (`<elasticity elastic2d>`, MuJoCo's `elastic2d_map`,
/// `xml_native_reader.cc:924-929`): the 2-D elasticity of a dim-2 flex, none
/// by default (`mjs_defaultFlex`). A flex of dim 1 or 3 has none whatever it
/// says, as MuJoCo's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub enum FlexElastic2d {
    /// No 2-D elasticity (`none`).
    #[default]
    None,
    /// Bending (`bend`).
    Bend,
    /// Stretching, MuJoCo's membrane (`stretch`).
    Stretch,
    /// Bending and stretching (`both`).
    Both,
}

impl FlexElastic2d {
    /// `bend` or `both`.
    #[must_use]
    pub fn bends(self) -> bool {
        matches!(self, Self::Bend | Self::Both)
    }

    /// `stretch` or `both`.
    #[must_use]
    pub fn stretches(self) -> bool {
        matches!(self, Self::Stretch | Self::Both)
    }
}

/// Parsed `<flex>` element from `<deformable>`.
///
/// Represents a deformable flex body with vertices, elements, and material/collision
/// properties. Maps to MuJoCo's `<flex>` element within `<deformable>`.
///
/// Contact parameters come from `<flex><contact>`, elasticity from `<flex><elasticity>`,
/// and edge spring-damper from `<flex><edge>`. Direct `<flex>` attributes are
/// `name`, `material`, `radius`, `rgba`, `flatskin`, `dim`, `group`, `body`,
/// `node`, `vertex`, `element`, `texcoord` and `elemtexcoord`.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
// Mirrors MuJoCo's `<flex>` element and its children: `flatskin`,
// `internal`, `vertcollide` and `passive` are each a bool in its schema.
#[allow(clippy::struct_excessive_bools)]
pub struct MjcfFlex {
    // --- Direct <flex> attributes ---
    /// Flex name.
    pub name: String,
    /// The material it names (a `<flex>`'s or its `<flexcomp>`'s); an empty
    /// one is none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub material: Option<String>,
    /// Dimensionality: 1=cable, 2=shell, 3=solid.
    pub dim: usize,
    /// Collision vertex radius `[m]`.
    pub radius: f64,
    /// A `<flex>`'s vertex bodies, one per vertex: each vertex is the body
    /// it names, as MuJoCo 3.5.0's `vertbody`; a body-level flexcomp's names
    /// the bodies it made, and its holding body for a pinned point.
    pub body: Vec<String>,
    /// A `<flex>`'s `node` bodies (MuJoCo's trilinear interpolation): refused,
    /// a stated limitation, after MuJoCo's checks of its collisions, its node
    /// count, its node names and, with a Young's modulus, its element count;
    /// empty when the attribute is omitted or empty; a body-level flexcomp of
    /// an interpolated dof fills it, and its flex is refused for its node after
    /// the keyframes (`D-FLEXCOMP-FORM`), a `<flex>`'s where the builder meets it.
    pub node: Vec<String>,
    /// Visualization group (0-5).
    pub group: i32,
    /// Its colour (`rgba`, MuJoCo's default 0.5 0.5 0.5 1), read as floats:
    /// MuJoCo's renderer draws it, and no computation reads it, so the model
    /// does not keep it (registry `D-FLEX-VISUAL`).
    pub rgba: Vector4<f64>,
    /// Whether its skin is drawn flat (`flatskin`, default false): drawing
    /// only, not kept in the model (registry `D-FLEX-VISUAL`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub flatskin: bool,

    // --- <flex><contact> child element attributes ---
    /// Contact priority (default 0). Higher priority geom's params win.
    pub priority: i32,
    /// Solver parameter mixing weight (default 1.0).
    pub solmix: f64,
    /// Contact gap — buffer zone within margin (default 0.0).
    pub gap: f64,
    /// Collision friction coefficients: tangential, torsional, rolling.
    pub friction: Vector3<f64>,
    /// Collision contact dimensionality (1, 3, or 4).
    pub condim: i32,
    /// Collision margin `[m]`.
    pub margin: f64,
    /// Solver reference parameters.
    pub solref: [f64; 2],
    /// Solver impedance parameters.
    pub solimp: [f64; 5],
    /// Collision type bitmask (default 1). Used for flex-rigid and flex-flex
    /// bitmask filtering: collision proceeds when
    /// `(flex_contype & geom_conaffinity) != 0 || (geom_contype & flex_conaffinity) != 0`.
    pub contype: Option<i32>,
    /// Collision affinity bitmask (default 1). See `contype`.
    pub conaffinity: Option<i32>,
    /// Self-collision broadphase mode. MuJoCo keyword: [none, narrow, bvh, sap, auto].
    /// None = absent (default "auto"); Some("none") = disabled; other = enabled.
    pub selfcollide: Option<String>,
    /// Internal collision flag (default false, MuJoCo's): each element against
    /// the vertices of its pairs, a tetrahedron's faces against their opposite
    /// vertices.
    pub internal: bool,
    /// Number of active element layers (default 1, MuJoCo's): a dim-3
    /// element is active while its layer, its distance from the border, is
    /// below it (`mj_isElemActive`).
    pub activelayers: i32,
    /// Vertex spheres (default false, MuJoCo's): a flexcomp's loader gives
    /// each vertex body it makes, not a pinned vertex's, a sphere geom of the
    /// flex's radius in group 4, as MuJoCo's flexcomp (`user_flexcomp.cc:
    /// 505-511`). On a `<flex>` it is read and does nothing, as in MuJoCo.
    pub vertcollide: bool,
    /// Passive contact flag (default false, MuJoCo's). When true, flex
    /// contacts generate passive forces only (no constraint solver
    /// involvement).
    pub passive: bool,

    // --- <flex><elasticity> child element attributes ---
    /// Young's modulus `[Pa]`.
    pub young: f64,
    /// Poisson's ratio.
    pub poisson: f64,
    /// Damping coefficient.
    pub damping: f64,
    /// Shell thickness `[m]` (dim=2 only). -1 = "not set".
    pub thickness: f64,
    /// Its 2-D elasticity (`elastic2d`).
    pub elastic2d: FlexElastic2d,

    /// Bending model selection (default: Cotangent = MuJoCo-conformant).
    /// CortenForge extension attribute — not in MuJoCo schema; written only
    /// beside `elastic2d` bend or both.
    pub bending_model: FlexBendingType,

    // --- <flex><edge> child element attributes ---
    /// Passive edge spring stiffness. Default 0.0 = disabled.
    /// Used for direct spring-damper forces in the passive force path.
    pub edge_stiffness: f64,
    /// Passive edge damping coefficient. Default 0.0 = disabled.
    pub edge_damping: f64,
    /// A `<flexcomp>`'s `<edge equality="true">` or `"vert"`: the loader gives
    /// the flex an unnamed, active flex equality after the document's
    /// `<equality>` elements, unless the flexcomp is rigid (every vertex
    /// pinned), as MuJoCo 3.5.0's flexcomp makes one
    /// (`user_flexcomp.cc:463-467`, `:643-649`); a vertex one is refused after
    /// the keyframes ([`MjcfFlexcompEdgeEquality::vertices`]).
    pub edge_equality: Option<MjcfFlexcompEdgeEquality>,

    // --- Structural data arrays ---
    /// A `<flex>`'s `vertex`: each vertex's offset in its body (sim-mjcf
    /// takes only zero offsets, but a body-level flexcomp's on its holding
    /// body; empty when the attribute is omitted).
    pub vertices: Vec<Vector3<f64>>,
    /// Element connectivity (each element is a list of vertex indices).
    pub elements: Vec<Vec<usize>>,
    /// Its texture coordinates (`texcoord`), read as floats: counted as
    /// MuJoCo's compiler counts them, two a vertex where `elemtexcoord` names
    /// none (`builder::flex`), and not kept in the model, which draws nothing
    /// (registry `D-FLEX-VISUAL`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub texcoord: Option<Vec<f64>>,
    /// Its elements' texture coordinate ids (`elemtexcoord`), as written:
    /// where it names any, the texture coordinates are not counted, as
    /// MuJoCo's compiler counts them; not kept in the model (registry
    /// `D-FLEX-VISUAL`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub elemtexcoord: Option<Vec<i32>>,
    /// The body holding the body-level `<flexcomp>` that made this flex, or
    /// `None` for a `<flex>`: a vertex on it is a pinned point (every point of
    /// a rigid flexcomp), which the builder gives a jointless body of its own
    /// (registry `D-FLEX-PINNED-BODY`), and what sim-core does not take of
    /// it is refused after the keyframes.
    pub flexcomp_holder: Option<String>,
}

impl Default for MjcfFlex {
    fn default() -> Self {
        Self {
            // Direct <flex> attributes
            name: String::new(),
            material: None,
            dim: 2,
            radius: 0.005,
            body: Vec::new(),
            node: Vec::new(),
            group: 0,
            rgba: Vector4::new(0.5, 0.5, 0.5, 1.0),
            flatskin: false,
            // <contact> child element (MuJoCo defaults)
            priority: 0,
            solmix: 1.0,
            gap: 0.0,
            friction: Vector3::new(1.0, 0.005, 0.0001),
            condim: 3,
            margin: 0.0,
            solref: [0.02, 1.0],
            solimp: [0.9, 0.95, 0.001, 0.5, 2.0],
            contype: None,      // MuJoCo default: 1
            conaffinity: None,  // MuJoCo default: 1
            selfcollide: None,  // MuJoCo default is "auto" (enabled)
            internal: false,    // MuJoCo default
            activelayers: 1,    // MuJoCo default
            vertcollide: false, // MuJoCo default
            passive: false,     // MuJoCo default
            // <elasticity> child element (MuJoCo defaults)
            young: 0.0, // MuJoCo default; was 1e6
            poisson: 0.0,
            damping: 0.0,
            thickness: -1.0, // MuJoCo default sentinel "not set"; was 0.001
            elastic2d: FlexElastic2d::None,
            // Bending model (CortenForge extension)
            bending_model: FlexBendingType::Cotangent,
            // <edge> child element
            edge_stiffness: 0.0,
            edge_damping: 0.0,
            edge_equality: None,
            // Structural data
            vertices: Vec::new(),
            elements: Vec::new(),
            texcoord: None,
            elemtexcoord: None,
            flexcomp_holder: None,
        }
    }
}

// ============================================================================
// Plugin/Extension Types (§66)
// ============================================================================

/// Plugin configuration key-value pair (from `<config>` element).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfPluginConfig {
    /// Configuration key.
    pub key: String,
    /// Configuration value.
    pub value: String,
}

/// Plugin instance declaration (from `<instance>` under `<extension>/<plugin>`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfPluginInstance {
    /// Instance name (required, referenced by elements).
    pub name: String,
    /// Configuration key-value pairs.
    pub config: Vec<MjcfPluginConfig>,
}

/// Plugin type declaration (from `<plugin>` under `<extension>`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfExtensionPlugin {
    /// Plugin type name (e.g., "mujoco.elasticity.cable").
    pub plugin: String,
    /// Named instances.
    pub instances: Vec<MjcfPluginInstance>,
}

/// Extension element (top-level `<extension>`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfExtension {
    /// Plugin type declarations.
    pub plugins: Vec<MjcfExtensionPlugin>,
}

/// Plugin reference on an element (body, geom, actuator, sensor).
/// Parsed from `<plugin>` child element on a body/geom, or from
/// plugin/instance attributes on actuator/sensor.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfPluginRef {
    /// Plugin type name.
    pub plugin: String,
    /// Reference to a named instance (from `<extension>`).
    pub instance: Option<String>,
    /// Inline configuration (when no instance reference).
    pub config: Vec<MjcfPluginConfig>,
    /// Whether this plugin reference is active.
    pub active: bool,
}

/// A complete MJCF model.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfModel {
    /// Model name.
    pub name: String,
    /// Global simulation options.
    pub option: MjcfOption,
    /// Compiler settings.
    pub compiler: MjcfCompiler,
    /// Default parameter classes.
    pub defaults: Vec<MjcfDefault>,
    /// Mesh assets.
    pub meshes: Vec<MjcfMesh>,
    /// Height field assets.
    pub hfields: Vec<MjcfHfield>,
    /// Its `<texture>`s, in order.
    #[cfg_attr(feature = "serde", serde(default))]
    pub textures: Vec<MjcfTexture>,
    /// Its `<material>`s, in order.
    #[cfg_attr(feature = "serde", serde(default))]
    pub materials: Vec<MjcfMaterial>,
    /// Root worldbody containing the body tree.
    pub worldbody: MjcfBody,
    /// Actuators.
    pub actuators: Vec<MjcfActuator>,
    /// Tendons.
    pub tendons: Vec<MjcfTendon>,
    /// Sensors.
    pub sensors: Vec<MjcfSensor>,
    /// Equality constraints.
    pub equality: MjcfEquality,
    /// Contact pairs and exclusions.
    pub contact: MjcfContact,
    /// Skinned meshes for visual deformation, in MuJoCo 3.5.0's order: the
    /// `<asset>` skins, then the `<deformable>` ones, whatever the document's
    /// order (its reader takes `<asset>` first); a model the loader checks
    /// also holds, after them, the skins its cables of boxes make.
    pub skins: Vec<MjcfSkin>,
    /// Flex deformable bodies.
    pub flex: Vec<MjcfFlex>,
    /// Keyframes for quick state reset.
    #[cfg_attr(feature = "serde", serde(default))]
    pub keyframes: Vec<MjcfKeyframe>,
    /// `<size nkey>`, the last one written: MuJoCo 3.5.0 adds unnamed
    /// keyframes, each an empty `<key/>`'s, after the written ones until
    /// there are this many (`user_model.cc:4858-4861`); 0 or less adds none.
    #[cfg_attr(feature = "serde", serde(default))]
    pub nkey: i32,
    /// `<size nuserdata>`, the last one written: sim-core keeps no user data,
    /// and MuJoCo 3.5.0 refuses a negative one where it makes its mjData,
    /// which the builder refuses there (registry `D-USERDATA`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub nuserdata: i32,
    /// `<size nuser_cam>`, the last one written: a camera's user data longer
    /// than it is refused (-1, the default: the longest camera's).
    pub nuser_cam: i32,
    /// Per-element user data sizes from `<size>` element.
    /// Number of user data floats per body. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_body: i32,
    /// Number of user data floats per joint. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_jnt: i32,
    /// Number of user data floats per geom. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_geom: i32,
    /// Number of user data floats per site. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_site: i32,
    /// Number of user data floats per tendon. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_tendon: i32,
    /// Number of user data floats per actuator. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_actuator: i32,
    /// Number of user data floats per sensor. -1 = auto-size (default), >= 0 = explicit.
    pub nuser_sensor: i32,
    /// Extension declarations (plugin types + instances). §66.
    #[cfg_attr(feature = "serde", serde(default))]
    pub extensions: Vec<MjcfExtension>,
    /// The `<custom>` sections' numerics, in document order.
    #[cfg_attr(feature = "serde", serde(default))]
    pub numerics: Vec<MjcfNumeric>,
    /// The `<custom>` sections' texts, in document order.
    #[cfg_attr(feature = "serde", serde(default))]
    pub texts: Vec<MjcfText>,
    /// The `<custom>` sections' tuples, in document order: each element
    /// MuJoCo 3.5.0 resolves is looked up (`builder`), and the bodies
    /// `fusestatic` keeps and the geoms `discardvisual` keeps for one are
    /// kept (`user_model.cc:4254`, `user_objects.cc:7918`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub tuples: Vec<MjcfTuple>,
    /// The `<statistic>` section's values, as written.
    #[cfg_attr(feature = "serde", serde(default))]
    pub statistic: MjcfStatistic,
}

/// A `<statistic>`'s values, each `None` where unwritten.
///
/// They are read as MuJoCo 3.5.0's reader reads them
/// (`mjXReader::Statistic`), an `extent` not above zero refused. MuJoCo's
/// compiler puts each written one in place of the one it computes
/// (`user_model.cc:5142-5146`); of them only `meaninertia` reaches the
/// physics (the solvers' scale), and sim-core computes its own, so a written
/// `meaninertia` is refused (registry `D-STATISTIC-MEANINERTIA`) and the
/// others have no effect.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfStatistic {
    /// The mean diagonal of the mass matrix at `qpos0`.
    pub meaninertia: Option<f64>,
    /// The mean mass of the bodies but the world.
    pub meanmass: Option<f64>,
    /// The mean size of the bodies but the world.
    pub meansize: Option<f64>,
    /// The model's extent, above zero.
    pub extent: Option<f64>,
    /// The model's centre.
    pub center: Option<Vector3<f64>>,
}

/// A `<custom><numeric>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `mjXReader::Custom` reads it (`xml_native_reader.cc:3036-3067`):
/// its name and its data, as many values as its size, zeros past those
/// written. None of it reaches sim-core's `Model` (registry
/// `D-CUSTOM-NUMERIC-TEXT`).
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfNumeric {
    /// Its name, which MuJoCo requires (it may be empty).
    pub name: String,
    /// Its values.
    pub data: Vec<f64>,
}

/// A `<custom><text>`, as MuJoCo 3.5.0's reader reads one.
///
/// Read as `mjXReader::Custom` reads it (`xml_native_reader.cc:3070-3089`):
/// its name and its text. None of it reaches sim-core's `Model` (registry
/// `D-CUSTOM-NUMERIC-TEXT`).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfText {
    /// Its name, which MuJoCo requires (it may be empty).
    pub name: String,
    /// Its text, not empty.
    pub data: String,
}

/// A `<custom><tuple>`, its elements as written.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTuple {
    /// Its name, which MuJoCo requires.
    pub name: String,
    /// Its `<element>`s, as written.
    pub elements: Vec<MjcfTupleElement>,
}

/// One `<element>` of a tuple: the object it names, by its type's keyword
/// (`body`, `geom`, …) and its name.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
pub struct MjcfTupleElement {
    /// The object's type, as MuJoCo's keyword names it (`body`, `geom`, …).
    pub objtype: String,
    /// The object's name.
    pub objname: String,
}

/// The name MuJoCo 3.5.0 gives a model written without one
/// (`user_model.cc:158`).
pub const DEFAULT_MODEL_NAME: &str = "MuJoCo Model";

impl Default for MjcfModel {
    fn default() -> Self {
        Self {
            name: DEFAULT_MODEL_NAME.to_string(),
            option: MjcfOption::default(),
            compiler: MjcfCompiler::default(),
            defaults: Vec::new(),
            meshes: Vec::new(),
            hfields: Vec::new(),
            textures: Vec::new(),
            materials: Vec::new(),
            worldbody: MjcfBody::new("world"),
            actuators: Vec::new(),
            tendons: Vec::new(),
            sensors: Vec::new(),
            equality: MjcfEquality::default(),
            contact: MjcfContact::default(),
            skins: Vec::new(),
            flex: Vec::new(),
            keyframes: Vec::new(),
            nkey: 0,
            nuserdata: 0,
            nuser_cam: -1,
            nuser_body: -1,
            nuser_jnt: -1,
            nuser_geom: -1,
            nuser_site: -1,
            nuser_tendon: -1,
            nuser_actuator: -1,
            nuser_sensor: -1,
            extensions: Vec::new(),
            numerics: Vec::new(),
            texts: Vec::new(),
            tuples: Vec::new(),
            statistic: MjcfStatistic::default(),
        }
    }
}

impl MjcfModel {
    /// Create a new model with a name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Default::default()
        }
    }

    /// Add a default class.
    #[must_use]
    pub fn with_default(mut self, default: MjcfDefault) -> Self {
        self.defaults.push(default);
        self
    }

    /// Add a body to the worldbody.
    #[must_use]
    pub fn with_body(mut self, body: MjcfBody) -> Self {
        self.worldbody.children.push(body);
        self
    }

    /// Add an actuator.
    #[must_use]
    pub fn with_actuator(mut self, actuator: MjcfActuator) -> Self {
        self.actuators.push(actuator);
        self
    }

    /// Get a flattened list of all bodies (breadth-first), the worldbody's
    /// children first; bodies inside frames are not listed.
    #[must_use]
    pub fn all_bodies(&self) -> Vec<&MjcfBody> {
        let mut bodies = Vec::new();
        let mut queue: std::collections::VecDeque<&MjcfBody> =
            self.worldbody.children.iter().collect();
        while let Some(body) = queue.pop_front() {
            bodies.push(body);
            queue.extend(body.children.iter());
        }
        bodies
    }

    /// The first body named `name`, depth-first from the worldbody's children,
    /// found without recursing; bodies inside frames are not searched.
    #[must_use]
    pub fn body(&self, name: &str) -> Option<&MjcfBody> {
        self.bodies_depth_first().find(|b| b.name == name)
    }

    /// The first joint named `name`, a body's joints before its children's,
    /// depth-first, found without recursing; bodies inside frames are not
    /// searched.
    #[must_use]
    pub fn joint(&self, name: &str) -> Option<&MjcfJoint> {
        self.bodies_depth_first()
            .find_map(|b| b.joints.iter().find(|j| j.name == name))
    }

    /// The bodies below the worldbody, each before its children, the children
    /// in order.
    fn bodies_depth_first(&self) -> impl Iterator<Item = &MjcfBody> {
        let mut stack: Vec<&MjcfBody> = self.worldbody.children.iter().rev().collect();
        std::iter::from_fn(move || {
            let body = stack.pop()?;
            stack.extend(body.children.iter().rev());
            Some(body)
        })
    }

    /// Get a mesh asset by name.
    #[must_use]
    pub fn mesh(&self, name: &str) -> Option<&MjcfMesh> {
        self.meshes.iter().find(|m| m.name == name)
    }

    /// Add a mesh asset to the model.
    #[must_use]
    pub fn with_mesh(mut self, mesh: MjcfMesh) -> Self {
        self.meshes.push(mesh);
        self
    }

    /// Add a skin to the model.
    #[must_use]
    pub fn with_skin(mut self, skin: MjcfSkin) -> Self {
        self.skins.push(skin);
        self
    }

    /// Get a skin by name.
    #[must_use]
    pub fn skin(&self, name: &str) -> Option<&MjcfSkin> {
        self.skins.iter().find(|s| s.name == name)
    }

    /// Add a tendon to the model.
    #[must_use]
    pub fn with_tendon(mut self, tendon: MjcfTendon) -> Self {
        self.tendons.push(tendon);
        self
    }

    /// Get a tendon by name.
    #[must_use]
    pub fn tendon(&self, name: &str) -> Option<&MjcfTendon> {
        self.tendons.iter().find(|t| t.name == name)
    }

    /// Add a sensor to the model.
    #[must_use]
    pub fn with_sensor(mut self, sensor: MjcfSensor) -> Self {
        self.sensors.push(sensor);
        self
    }

    /// Get a sensor by name.
    #[must_use]
    pub fn sensor(&self, name: &str) -> Option<&MjcfSensor> {
        self.sensors.iter().find(|s| s.name == name)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_option_default() {
        let option = MjcfOption::default();
        assert_relative_eq!(option.timestep, 0.002, epsilon = 1e-10);
        assert_relative_eq!(option.gravity.z, -9.81, epsilon = 1e-10);
    }

    #[test]
    fn test_inertial_matrix() {
        let inertial = MjcfInertial {
            mass: 2.0,
            diaginertia: Some(Vector3::new(1.0, 2.0, 3.0)),
            ..Default::default()
        };

        let m = inertial.inertia_matrix();
        assert_relative_eq!(m[(0, 0)], 1.0, epsilon = 1e-10);
        assert_relative_eq!(m[(1, 1)], 2.0, epsilon = 1e-10);
        assert_relative_eq!(m[(2, 2)], 3.0, epsilon = 1e-10);
        assert_relative_eq!(m[(0, 1)], 0.0, epsilon = 1e-10); // Off-diagonal
    }

    #[test]
    fn an_inertial_with_no_inertia_written_has_mujocos_inertia_0() {
        assert_eq!(
            MjcfInertial::with_mass(2.0).inertia_matrix(),
            Matrix3::zeros()
        );
    }

    #[test]
    fn test_geom_type_parse() {
        assert_eq!(MjcfGeomType::from_str("sphere"), Some(MjcfGeomType::Sphere));
        assert_eq!(MjcfGeomType::from_str("box"), Some(MjcfGeomType::Box));
        assert_eq!(
            MjcfGeomType::from_str("capsule"),
            Some(MjcfGeomType::Capsule)
        );
        assert_eq!(MjcfGeomType::from_str("invalid"), None);
    }

    #[test]
    fn test_joint_type_dof() {
        assert_eq!(MjcfJointType::Hinge.dof(), 1);
        assert_eq!(MjcfJointType::Slide.dof(), 1);
        assert_eq!(MjcfJointType::Ball.dof(), 3);
        assert_eq!(MjcfJointType::Free.dof(), 6);
    }

    /// A body's and a geom's `rotation` is the orientation the builder loads,
    /// bit for bit, for each alternative and in degrees and radians.
    #[test]
    fn rotation_is_the_orientation_the_builder_loads() {
        for (compiler, attr) in [
            ("", r#"euler="0 0 90""#),
            (
                r#"<compiler angle="radian" eulerseq="ZYX"/>"#,
                r#"euler="0.3 0.2 0.1""#,
            ),
            ("", r#"axisangle="1 2 3 45""#),
            ("", r#"xyaxes="1 2 3 -1 0.5 0.2""#),
            ("", r#"zaxis="1 0 0""#),
            ("", r#"quat="0.98 0.05 0.1 0.15""#),
        ] {
            let xml = format!(
                r#"<mujoco>{compiler}<worldbody><body name="b" {attr}><joint type="hinge"/><geom type="box" size="0.1 0.2 0.3" {attr}/></body></worldbody></mujoco>"#
            );
            let mjcf = crate::parse_mjcf_str(&xml).expect("parses");
            let model = crate::load_model(&xml).expect("loads");
            let body = &mjcf.worldbody.children[0];
            let bits = |q: UnitQuaternion<f64>| q.into_inner().coords.map(f64::to_bits);
            assert_eq!(
                bits(body.rotation(&mjcf.compiler).expect("resolves")),
                bits(model.body_quat[1]),
                "body {attr}"
            );
            assert_eq!(
                bits(body.geoms[0].rotation(&mjcf.compiler).expect("resolves")),
                bits(model.geom_quat[0]),
                "geom {attr}"
            );
        }
    }

    #[test]
    fn test_model_builder() {
        let model = MjcfModel::new("test_model")
            .with_body(
                MjcfBody::new("body1")
                    .with_pos(1.0, 0.0, 0.0)
                    .with_geom(MjcfGeom::sphere(0.1))
                    .with_joint(MjcfJoint::hinge("joint1", Vector3::z())),
            )
            .with_actuator(MjcfActuator::motor("motor1", "joint1"));

        assert_eq!(model.name, "test_model");
        assert_eq!(model.worldbody.children.len(), 1);
        assert_eq!(model.actuators.len(), 1);

        assert!(model.body("body1").is_some());
        assert!(model.joint("joint1").is_some());
    }
}
