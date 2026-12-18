//! Mechanism builder and validated mechanism type.
//!
//! A [`Mechanism`] is a validated multi-part assembly: parts connected by joints,
//! routed with tendons, driven by actuators. It is the atomic unit of design in
//! cf-design.
//!
//! Build a mechanism using [`MechanismBuilder`]:
//!
//! ```
//! use cf_design::{
//!     Mechanism, Part, Material, Solid, JointDef, JointKind,
//!     TendonDef, TendonWaypoint, ActuatorDef, ActuatorKind, PrintProfile,
//! };
//! use nalgebra::{Point3, Vector3};
//!
//! let pla = Material::new("PLA", 1250.0);
//!
//! let mechanism = Mechanism::builder("two_finger_gripper")
//!     .part(Part::new("palm", Solid::cuboid(Vector3::new(18.0, 22.0, 4.0)), pla.clone()))
//!     .part(Part::new("finger_1", Solid::capsule(3.0, 12.0), pla.clone()))
//!     .joint(JointDef::new(
//!         "knuckle_1", "palm", "finger_1",
//!         JointKind::Revolute,
//!         Point3::new(10.0, 20.0, 0.0),
//!         Vector3::x(),
//!     ))
//!     .build();
//!
//! assert_eq!(mechanism.name(), "two_finger_gripper");
//! assert_eq!(mechanism.parts().len(), 2);
//! ```
//!
//! Validation runs automatically in [`MechanismBuilder::build`], or explicitly
//! via [`MechanismBuilder::validate`].

use std::collections::{HashMap, HashSet};
use std::fmt;

use nalgebra::Vector3;

use super::actuator::{ActuatorDef, ActuatorTarget};
use super::joint::JointDef;
use super::linkage::LinkageDef;
use super::part::Part;
use super::print::PrintProfile;
use super::tendon::TendonDef;

// ── MechanismError ──────────────────────────────────────────────────────

/// Structural validation error in a mechanism definition.
///
/// These represent programming errors — invalid cross-references between
/// parts, joints, tendons, and actuators. Distinct from [`super::DesignWarning`],
/// which represents manufacturing constraint violations.
// ⚠ `Eq` is gone: `PartMeshesTooCoarse` carries the resolutions it tried, and
// a resolution is an `f64`. `PartialEq` stays, which is what comparisons in
// tests actually use; nothing in the workspace put a `MechanismError` in a set.
// ⚠ `#[non_exhaustive]` so a new failure mode is an ADDITION rather than a
// breaking change. This enum grows: `PartMeshesTooCoarse` arrived with the
// MJCF refinement and `PartHasMultipleParents` with the one-parent rule, two
// PRs running. Adding the attribute is itself breaking for an outside
// exhaustive `match`, so it is free now — cf-design is not published and
// nothing in the workspace matches on this — and costs a major version the
// day it ships. Variants stay constructible; only exhaustive matching outside
// this crate is refused, and the `Display` impl below is unaffected.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum MechanismError {
    /// Two parts share the same name.
    DuplicatePart(String),
    /// Two joints share the same name.
    DuplicateJoint(String),
    /// Two tendons share the same name.
    DuplicateTendon(String),
    /// Two actuators share the same name.
    DuplicateActuator(String),
    /// Two linkages share the same name.
    DuplicateLinkage(String),
    /// A linkage references a part that does not exist.
    LinkageRefersToUnknownPart {
        /// Linkage name.
        linkage: String,
        /// The unknown part name.
        part: String,
    },
    /// A part's joints name more than one PARENT.
    ///
    /// ⚠⚠ **Not "more than one joint" — more than one parent.** Several joints
    /// to the SAME parent are legitimate and tested: that is how a multi-DOF
    /// connection is spelled without a ball joint, and a prismatic plus a
    /// revolute is a cylindrical joint. `to_model` emits every one of them as
    /// a degree of freedom and places each at its own anchor, so nothing is
    /// lost. This error is only about a body claiming two PARENTS.
    ///
    /// ⛔⛔ Refused rather than resolved, because the resolution was SILENT.
    /// A kinematic tree gives a body one parent, and `to_model` keeps the
    /// FIRST parent named — so the second link was dropped and the body hung
    /// off a different parent than the one written, with nothing to say so. A
    /// tree that looks like an answer is worse than an error.
    ///
    /// ★ [`LinkageDef`] is how a part is tied to something
    /// that is not its tree parent — that is what it was added for.
    PartHasMultipleParents {
        /// The child part.
        part: String,
        /// The distinct parents its joints name, in declaration order. The
        /// first is the one `to_model` would have used.
        parents: Vec<String>,
    },
    /// A part is welded and articulated at the same time.
    ///
    /// A [`JointKind::Fixed`](super::JointKind::Fixed) joint says the child cannot
    /// move relative to its parent; any other joint on the same child says it
    /// can. The two cannot both hold, and physics would silently keep the
    /// articulation and discard the weld, so this is refused instead.
    PartIsWeldedAndArticulated {
        /// The child part carrying both.
        part: String,
        /// The weld.
        weld: String,
        /// The joint that contradicts it.
        other: String,
    },
    /// A joint references a part that does not exist.
    JointRefersToUnknownPart {
        /// Joint name.
        joint: String,
        /// The unknown part name (parent or child).
        part: String,
    },
    /// A tendon waypoint references a part that does not exist.
    TendonRefersToUnknownPart {
        /// Tendon name.
        tendon: String,
        /// The unknown part name.
        part: String,
    },
    /// An actuator references a tendon that does not exist.
    ActuatorRefersToUnknownTendon {
        /// Actuator name.
        actuator: String,
        /// The unknown tendon name.
        tendon: String,
    },
    /// An actuator references a joint that does not exist.
    ActuatorRefersToUnknownJoint {
        /// Actuator name.
        actuator: String,
        /// The unknown joint name.
        joint: String,
    },
    /// An actuator targets a [`JointKind::Fixed`](super::JointKind::Fixed) weld joint.
    ///
    /// A weld emits no degree of freedom in physics, so it cannot be actuated.
    ActuatorTargetsFixedJoint {
        /// Actuator name.
        actuator: String,
        /// The fixed joint name.
        joint: String,
    },
    /// A collision exclusion pair references a part that does not exist.
    CollisionExcludeRefersToUnknownPart {
        /// The declared `(part_a, part_b)` exclusion pair.
        pair: (String, String),
        /// The unknown part name.
        part: String,
    },
    /// A part is not referenced by any joint (neither as parent nor child).
    OrphanPart(String),
    /// A part's solid has no finite bounding box (e.g. a bare infinite
    /// `Plane`), so it cannot be voxelized into an SDF collision grid.
    ///
    /// Surfaced by [`Mechanism::to_model`](super::Mechanism::to_model), not
    /// by [`validate`](MechanismBuilder::validate): an unbounded part is
    /// still exportable via `to_shapes`/`to_mjcf`/`to_stl_kit` (which skip
    /// it or emit an empty mesh); only physics voxelization requires bounds.
    PartHasNoFiniteBounds(String),
    /// A part is not reachable from any root body, so it cannot be placed
    /// in the kinematic tree — its joints form a cycle (e.g. A is B's child
    /// and B is A's child, with no path to `world`).
    ///
    /// Surfaced by [`Mechanism::to_model`](super::Mechanism::to_model).
    PartNotReachable(String),
    /// A part could not be meshed finely enough for MuJoCo to accept it.
    ///
    /// ⚠ MuJoCo refuses a `<mesh>` with fewer than 4 vertices, and it refuses
    /// the WHOLE FILE for one of them. A single resolution cannot serve an
    /// assembly spanning a 750 mm wheel and a 2 mm wall: measured on cf-trike
    /// at 20 mm, 10 of 34 parts meshed to zero vertices.
    PartMeshesTooCoarse {
        /// The part that would not mesh.
        part: String,
        /// The resolution the caller asked for, in mm.
        requested_mm: f64,
        /// The finest this tried before giving up, in mm.
        finest_mm: f64,
    },
    /// An actuator's length range, as MuJoCo's compiler computes it
    /// ([`mujoco::set_length_range`]), refuses the model: a muscle
    /// whose tendon does not lengthen at the rest pose (its points in line
    /// through the joint), whose run finds an empty range, is one.
    LengthRange(mujoco::LengthRangeError),
    /// Model specification compilation failed ([`mujoco::compile_spec`]).
    Compile(mujoco::SpecError),
}

impl fmt::Display for MechanismError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicatePart(name) => write!(f, "duplicate part name: \"{name}\""),
            Self::DuplicateJoint(name) => write!(f, "duplicate joint name: \"{name}\""),
            Self::DuplicateTendon(name) => write!(f, "duplicate tendon name: \"{name}\""),
            Self::DuplicateActuator(name) => write!(f, "duplicate actuator name: \"{name}\""),
            Self::DuplicateLinkage(name) => write!(f, "duplicate linkage name: \"{name}\""),
            Self::LinkageRefersToUnknownPart { linkage, part } => write!(
                f,
                "linkage \"{linkage}\" references unknown part \"{part}\""
            ),
            Self::PartHasMultipleParents { part, parents } => write!(
                f,
                "part \"{part}\" is a child of more than one parent ({}): a \
                 kinematic tree gives a body one parent, and only the first is \
                 kept. Several joints to the SAME parent are fine — that is a \
                 multi-DOF connection — but a second parent needs a LinkageDef",
                parents
                    .iter()
                    .map(|p| format!("\"{p}\""))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            Self::PartIsWeldedAndArticulated { part, weld, other } => write!(
                f,
                "part \"{part}\" is welded by \"{weld}\" and articulated by \"{other}\": \
                 a weld permits no relative motion, so the two contradict"
            ),
            Self::JointRefersToUnknownPart { joint, part } => {
                write!(f, "joint \"{joint}\" references unknown part \"{part}\"")
            }
            Self::TendonRefersToUnknownPart { tendon, part } => {
                write!(f, "tendon \"{tendon}\" references unknown part \"{part}\"")
            }
            Self::ActuatorRefersToUnknownTendon { actuator, tendon } => {
                write!(
                    f,
                    "actuator \"{actuator}\" references unknown tendon \"{tendon}\""
                )
            }
            Self::ActuatorRefersToUnknownJoint { actuator, joint } => {
                write!(
                    f,
                    "actuator \"{actuator}\" references unknown joint \"{joint}\""
                )
            }
            Self::ActuatorTargetsFixedJoint { actuator, joint } => {
                write!(
                    f,
                    "actuator \"{actuator}\" targets fixed (weld) joint \"{joint}\": \
                     a weld has 0 DOF and cannot be actuated"
                )
            }
            Self::CollisionExcludeRefersToUnknownPart { pair, part } => {
                write!(
                    f,
                    "collision exclude (\"{}\", \"{}\") references unknown part \"{part}\"",
                    pair.0, pair.1
                )
            }
            Self::PartMeshesTooCoarse {
                part,
                requested_mm,
                finest_mm,
            } => write!(
                f,
                "part \"{part}\" meshed to fewer than 4 vertices at {requested_mm} mm and \
                 still at {finest_mm} mm — MuJoCo rejects a mesh that small, and \
                 rejects the whole file with it"
            ),
            Self::OrphanPart(name) => {
                write!(f, "orphan part: \"{name}\" not connected by any joint")
            }
            Self::PartHasNoFiniteBounds(name) => write!(
                f,
                "part \"{name}\" has no finite bounds (e.g. an infinite plane); \
                 it cannot be voxelized into a collision geom"
            ),
            Self::PartNotReachable(name) => write!(
                f,
                "part \"{name}\" is not reachable from any root body; \
                 check for a joint cycle"
            ),
            Self::LengthRange(error) => write!(f, "{error}"),
            Self::Compile(error) => write!(f, "{error}"),
        }
    }
}

/// ⛔ Hand-written rather than derived, matching the workspace's other error
/// types (`sim_bridge::StepError`, `sim_gpu::GpuError`): `Display` above carries
/// the message, `LengthRange`'s wrapped error's included, so the default
/// `source()` is kept.
///
/// ★ It exists because a consumer cannot otherwise write `let xml =
/// mechanism.to_mjcf(20.0)?;` — the `?` needs this to reach `anyhow::Error`
/// or `Box<dyn Error>`. Gated from outside the crate by
/// `a_mechanism_error_crosses_a_question_mark` in `cf-design-tests`, because
/// in-crate the gap is invisible.
impl std::error::Error for MechanismError {}

// ── MechanismBuilder ────────────────────────────────────────────────────

/// Builder for constructing a validated [`Mechanism`].
///
/// Collects parts, joints, tendons, actuators, and an optional print profile.
/// Call [`build`](Self::build) to validate cross-references and apply tendon
/// channel subtraction.
#[derive(Debug)]
pub struct MechanismBuilder {
    name: String,
    parts: Vec<Part>,
    joints: Vec<JointDef>,
    linkages: Vec<LinkageDef>,
    tendons: Vec<TendonDef>,
    actuators: Vec<ActuatorDef>,
    collision_excludes: Vec<(String, String)>,
    mass_cell_mm: f64,
    timestep_s: f64,
    print_profile: Option<PrintProfile>,
}

impl MechanismBuilder {
    /// Add a part to the mechanism.
    #[must_use]
    pub fn part(mut self, part: Part) -> Self {
        self.parts.push(part);
        self
    }

    /// Add a linkage closing a loop the joint tree cannot express.
    #[must_use]
    pub fn linkage(mut self, linkage: LinkageDef) -> Self {
        self.linkages.push(linkage);
        self
    }

    /// Add a joint connecting two parts.
    #[must_use]
    pub fn joint(mut self, joint: JointDef) -> Self {
        self.joints.push(joint);
        self
    }

    /// Add a tendon routed through parts.
    #[must_use]
    pub fn tendon(mut self, tendon: TendonDef) -> Self {
        self.tendons.push(tendon);
        self
    }

    /// Add an actuator driving a tendon or joint.
    #[must_use]
    pub fn actuator(mut self, actuator: ActuatorDef) -> Self {
        self.actuators.push(actuator);
        self
    }

    /// Exclude collision detection between two parts (or a part and `"world"`).
    ///
    /// Order is symmetric: `(a, b)` and `(b, a)` exclude the same body pair,
    /// and duplicate pairs are deduplicated on [`build`](Self::build). Emitted
    /// in both [`Mechanism::to_model`] and [`Mechanism::to_mjcf`].
    ///
    /// # Panics
    ///
    /// Panics if either name is empty or if `part_a == part_b`.
    #[must_use]
    pub fn exclude_collision(
        mut self,
        part_a: impl Into<String>,
        part_b: impl Into<String>,
    ) -> Self {
        let a = part_a.into();
        let b = part_b.into();
        assert!(
            !a.is_empty() && !b.is_empty(),
            "collision exclude part names must not be empty"
        );
        assert!(a != b, "collision exclude cannot pair \"{a}\" with itself");
        self.collision_excludes.push((a, b));
        self
    }

    /// Override the voxel cell size (in mm) used to integrate mass, center of
    /// mass, and inertia tensors in [`Mechanism::to_model`] and
    /// [`Mechanism::to_mjcf`].
    ///
    /// Defaults to `1.0` mm. Because voxel integration evaluates
    /// `O(volume / cell_mm³)` SDF samples per part, coarsening this on large
    /// parts (e.g. `4.0`–`10.0` mm) speeds up model construction substantially
    /// while keeping `to_model` and `to_mjcf` identical.
    ///
    /// # Panics
    ///
    /// Panics if `cell_mm` is not positive and finite.
    #[must_use]
    pub fn mass_cell_size(mut self, cell_mm: f64) -> Self {
        assert!(
            cell_mm > 0.0 && cell_mm.is_finite(),
            "mass_cell_size must be positive and finite, got {cell_mm}"
        );
        self.mass_cell_mm = cell_mm;
        self
    }

    /// Override the simulation integration timestep (in seconds) emitted by
    /// [`Mechanism::to_model`] and [`Mechanism::to_mjcf`].
    ///
    /// Defaults to `0.0005` s (2 kHz) for mm-kg-s mechanisms (gravity
    /// `-9810 mm/s²`, contact `solref = [0.005, 1.0]`). Keep
    /// `solref[0] >= 2 * timestep` for contact stability (so at the default
    /// `solref[0] = 0.005` s, timesteps up to `0.0025` s stay inside the
    /// stability bound; larger steps require raising each colliding geom's
    /// `solref[0]` (`geom_solref[2 * g]`) on the compiled model).
    ///
    /// # Panics
    ///
    /// Panics if `dt_s` is not positive and finite.
    #[must_use]
    pub fn timestep(mut self, dt_s: f64) -> Self {
        assert!(
            dt_s > 0.0 && dt_s.is_finite(),
            "timestep must be positive and finite, got {dt_s}"
        );
        self.timestep_s = dt_s;
        self
    }

    /// Set the manufacturing print profile.
    #[must_use]
    pub const fn print_profile(mut self, profile: PrintProfile) -> Self {
        self.print_profile = Some(profile);
        self
    }

    /// Validate the mechanism definition without building.
    ///
    /// Returns all structural errors found. An empty vector means the
    /// mechanism is valid.
    #[must_use]
    pub fn validate(&self) -> Vec<MechanismError> {
        let mut errors = Vec::new();

        // ── Duplicate name detection ────────────────────────────────
        check_duplicates(self.parts.iter().map(Part::name), |name| {
            errors.push(MechanismError::DuplicatePart(name));
        });
        check_duplicates(self.joints.iter().map(JointDef::name), |name| {
            errors.push(MechanismError::DuplicateJoint(name));
        });
        check_duplicates(self.tendons.iter().map(TendonDef::name), |name| {
            errors.push(MechanismError::DuplicateTendon(name));
        });
        check_duplicates(self.actuators.iter().map(ActuatorDef::name), |name| {
            errors.push(MechanismError::DuplicateActuator(name));
        });

        // ── Cross-reference validation ──────────────────────────────
        let part_names: HashSet<&str> = self.parts.iter().map(Part::name).collect();
        let tendon_names: HashSet<&str> = self.tendons.iter().map(TendonDef::name).collect();

        // Joint parent/child must reference existing parts.
        // "world" is a special parent name (attaches to the world body).
        for joint in &self.joints {
            if joint.parent() != "world" && !part_names.contains(joint.parent()) {
                errors.push(MechanismError::JointRefersToUnknownPart {
                    joint: joint.name().to_owned(),
                    part: joint.parent().to_owned(),
                });
            }
            if !part_names.contains(joint.child()) {
                errors.push(MechanismError::JointRefersToUnknownPart {
                    joint: joint.name().to_owned(),
                    part: joint.child().to_owned(),
                });
            }
        }

        // Tendon waypoints must reference existing parts.
        for tendon in &self.tendons {
            let mut seen_parts = HashSet::new();
            for wp in tendon.waypoints() {
                // Only report each unknown part once per tendon.
                if !part_names.contains(wp.part()) && seen_parts.insert(wp.part().to_owned()) {
                    errors.push(MechanismError::TendonRefersToUnknownPart {
                        tendon: tendon.name().to_owned(),
                        part: wp.part().to_owned(),
                    });
                }
            }
        }

        // Actuator target must reference an existing tendon or non-fixed joint.
        self.validate_actuators(&tendon_names, &mut errors);

        // ── Collision excludes ──────────────────────────────────────
        for (a, b) in &self.collision_excludes {
            for part in [a, b] {
                if part != "world" && !part_names.contains(part.as_str()) {
                    errors.push(MechanismError::CollisionExcludeRefersToUnknownPart {
                        pair: (a.clone(), b.clone()),
                        part: part.clone(),
                    });
                }
            }
        }

        // ── Linkages ────────────────────────────────────────────────
        check_duplicates(self.linkages.iter().map(LinkageDef::name), |name| {
            errors.push(MechanismError::DuplicateLinkage(name));
        });
        for linkage in &self.linkages {
            for part in [linkage.a(), linkage.b()] {
                if !part_names.contains(part) {
                    errors.push(MechanismError::LinkageRefersToUnknownPart {
                        linkage: linkage.name().to_owned(),
                        part: part.to_owned(),
                    });
                }
            }
        }

        // ── A weld forbids any other joint on the same child ────────
        // `to_model` emits nothing for a weld and keeps the articulation, so
        // an unnoticed contradiction silently drops the constraint the author
        // wrote. Refuse rather than pick one.
        let mut weld_of: HashMap<&str, &str> = HashMap::new();
        for joint in self.joints.iter().filter(|j| j.kind().is_weld()) {
            weld_of.insert(joint.child(), joint.name());
        }
        for joint in self.joints.iter().filter(|j| !j.kind().is_weld()) {
            if let Some(weld) = weld_of.get(joint.child()) {
                errors.push(MechanismError::PartIsWeldedAndArticulated {
                    part: joint.child().to_owned(),
                    weld: (*weld).to_owned(),
                    other: joint.name().to_owned(),
                });
            }
        }

        // ── One PARENT per part ─────────────────────────────────────
        errors.extend(multiple_parent_errors(&self.joints));

        // ── Orphan parts ────────────────────────────────────────────
        // A part is orphaned if it is not referenced by any joint as
        // parent or child. Exception: if there are 0 or 1 parts total,
        // no joints are needed (degenerate mechanism or single-body).
        if self.parts.len() > 1 {
            let mut connected: HashSet<&str> = HashSet::new();
            for joint in &self.joints {
                connected.insert(joint.parent());
                connected.insert(joint.child());
            }
            for part in &self.parts {
                if !connected.contains(part.name()) {
                    errors.push(MechanismError::OrphanPart(part.name().to_owned()));
                }
            }
        }

        errors
    }

    fn validate_actuators(&self, tendon_names: &HashSet<&str>, errors: &mut Vec<MechanismError>) {
        let joint_kinds: HashMap<&str, super::joint::JointKind> =
            self.joints.iter().map(|j| (j.name(), j.kind())).collect();
        for actuator in &self.actuators {
            match actuator.target() {
                ActuatorTarget::Tendon(tendon) => {
                    if !tendon_names.contains(tendon.as_str()) {
                        errors.push(MechanismError::ActuatorRefersToUnknownTendon {
                            actuator: actuator.name().to_owned(),
                            tendon: tendon.clone(),
                        });
                    }
                }
                ActuatorTarget::Joint(joint) => match joint_kinds.get(joint.as_str()) {
                    None => {
                        errors.push(MechanismError::ActuatorRefersToUnknownJoint {
                            actuator: actuator.name().to_owned(),
                            joint: joint.clone(),
                        });
                    }
                    Some(kind) if kind.is_weld() => {
                        errors.push(MechanismError::ActuatorTargetsFixedJoint {
                            actuator: actuator.name().to_owned(),
                            joint: joint.clone(),
                        });
                    }
                    Some(_) => {}
                },
            }
        }
    }

    /// Validate and build the mechanism.
    ///
    /// Runs [`validate`](Self::validate) and asserts no errors. Then applies
    /// tendon channel subtraction to each part.
    ///
    /// # Panics
    ///
    /// Panics if validation finds any [`MechanismError`]s. Call
    /// [`validate`](Self::validate) first to inspect errors without panicking.
    #[must_use]
    pub fn build(self) -> Mechanism {
        let errors = self.validate();
        assert!(
            errors.is_empty(),
            "mechanism \"{}\" has {} validation error(s):\n{}",
            self.name,
            errors.len(),
            format_errors(&errors),
        );

        // Apply tendon channel subtraction to each part.
        let parts: Vec<Part> = self
            .parts
            .into_iter()
            .map(|part| part.with_tendon_channels(&self.tendons))
            .collect();

        // Deduplicate unordered collision exclusion pairs, preserving first-seen order.
        let mut seen_excludes: HashSet<(String, String)> = HashSet::new();
        let mut collision_excludes = Vec::with_capacity(self.collision_excludes.len());
        for (a, b) in self.collision_excludes {
            let key = if a <= b {
                (a.clone(), b.clone())
            } else {
                (b.clone(), a.clone())
            };
            if seen_excludes.insert(key) {
                collision_excludes.push((a, b));
            }
        }

        Mechanism {
            name: self.name,
            parts,
            joints: self.joints,
            linkages: self.linkages,
            tendons: self.tendons,
            actuators: self.actuators,
            collision_excludes,
            mass_cell_mm: self.mass_cell_mm,
            timestep_s: self.timestep_s,
            print_profile: self.print_profile,
        }
    }
}

/// Format a list of errors for a panic message.
fn format_errors(errors: &[MechanismError]) -> String {
    errors
        .iter()
        .enumerate()
        .map(|(i, e)| format!("  {}. {e}", i + 1))
        .collect::<Vec<_>>()
        .join("\n")
}

/// Every part whose joints name more than one PARENT.
///
/// ⚠⚠ **Parents, not joints.** Several joints to the SAME parent are a
/// multi-DOF connection — a prismatic plus a revolute is a cylindrical joint —
/// and [`Mechanism::to_model`] emits every one as a degree of freedom at its
/// own anchor, so nothing is lost and nothing is wrong. Counting JOINTS here
/// instead rejects `the_mass_matrix_is_complete_for_welds_and_for_multi_joint_bodies`,
/// which builds exactly that on purpose; an earlier draft of this did.
///
/// What a tree cannot hold is a second PARENT. `to_model` keeps the first
/// parent it sees, so the other link is dropped and the body hangs somewhere
/// other than where it was written, silently. [`LinkageDef`] is how a part is
/// tied to something that is not its tree parent.
fn multiple_parent_errors(joints: &[JointDef]) -> Vec<MechanismError> {
    let mut parents_of: HashMap<&str, Vec<&str>> = HashMap::new();
    for joint in joints {
        let seen = parents_of.entry(joint.child()).or_default();
        if !seen.contains(&joint.parent()) {
            seen.push(joint.parent());
        }
    }
    // ⚠ Sorted because `HashMap` iteration order is not stable, and this
    // output is read by people and asserted by tests.
    let mut multi: Vec<(&&str, &Vec<&str>)> =
        parents_of.iter().filter(|(_, p)| p.len() > 1).collect();
    multi.sort_unstable_by_key(|(child, _)| **child);
    multi
        .into_iter()
        .map(|(child, parents)| MechanismError::PartHasMultipleParents {
            part: (*child).to_owned(),
            parents: parents.iter().map(|p| (*p).to_owned()).collect(),
        })
        .collect()
}

/// Report duplicate names via a callback.
fn check_duplicates<'a>(names: impl Iterator<Item = &'a str>, mut report: impl FnMut(String)) {
    let mut seen = HashSet::new();
    for name in names {
        if !seen.insert(name) {
            report(name.to_owned());
        }
    }
}

// ── Mechanism ───────────────────────────────────────────────────────────

/// A validated multi-part mechanism assembly.
///
/// Created via [`MechanismBuilder`]. All cross-references are verified
/// and tendon channels are subtracted from parts at build time.
///
/// # Invariants
///
/// - All joint parent/child names reference parts that exist.
/// - All tendon waypoint part names reference parts that exist.
/// - All actuator targets reference existing tendons or non-fixed joints.
/// - All collision-exclusion pairs reference existing parts (or `"world"`).
/// - No orphan parts (every part reachable via joints, or single-part mechanism).
/// - Part solids have tendon channels already subtracted.
#[derive(Debug)]
pub struct Mechanism {
    name: String,
    parts: Vec<Part>,
    joints: Vec<JointDef>,
    linkages: Vec<LinkageDef>,
    tendons: Vec<TendonDef>,
    actuators: Vec<ActuatorDef>,
    collision_excludes: Vec<(String, String)>,
    mass_cell_mm: f64,
    timestep_s: f64,
    print_profile: Option<PrintProfile>,
}

impl Mechanism {
    /// Start building a new mechanism with the given name.
    ///
    /// # Panics
    ///
    /// Panics if `name` is empty.
    #[must_use]
    pub fn builder(name: impl Into<String>) -> MechanismBuilder {
        let name = name.into();
        assert!(!name.is_empty(), "mechanism name must not be empty");
        MechanismBuilder {
            name,
            parts: Vec::new(),
            joints: Vec::new(),
            linkages: Vec::new(),
            tendons: Vec::new(),
            actuators: Vec::new(),
            collision_excludes: Vec::new(),
            mass_cell_mm: super::model_builder::MASS_CELL_MM,
            timestep_s: super::model_builder::TIMESTEP_S,
            print_profile: None,
        }
    }

    /// Mechanism name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Parts (with tendon channels already subtracted).
    #[must_use]
    pub fn parts(&self) -> &[Part] {
        &self.parts
    }

    /// Linkages closing loops outside the joint tree.
    #[must_use]
    pub fn linkages(&self) -> &[LinkageDef] {
        &self.linkages
    }

    /// Joint definitions.
    #[must_use]
    pub fn joints(&self) -> &[JointDef] {
        &self.joints
    }

    /// Tendon definitions.
    #[must_use]
    pub fn tendons(&self) -> &[TendonDef] {
        &self.tendons
    }

    /// Actuator definitions.
    #[must_use]
    pub fn actuators(&self) -> &[ActuatorDef] {
        &self.actuators
    }

    /// Excluded collision body pairs `(part_a, part_b)`.
    #[must_use]
    pub fn collision_excludes(&self) -> &[(String, String)] {
        &self.collision_excludes
    }

    /// Mass-integration voxel cell size in mm (default `1.0`).
    #[must_use]
    pub const fn mass_cell_size(&self) -> f64 {
        self.mass_cell_mm
    }

    /// Simulation integration timestep in seconds (default `0.0005`).
    #[must_use]
    pub const fn timestep(&self) -> f64 {
        self.timestep_s
    }

    /// Manufacturing print profile, if set.
    #[must_use]
    pub const fn print_profile(&self) -> Option<&PrintProfile> {
        self.print_profile.as_ref()
    }

    /// Validate the mechanism against manufacturing constraints and geometric checks.
    ///
    /// Manufacturing checks (wall thickness, hole diameter, feature resolution)
    /// require a [`PrintProfile`] and are skipped without one.
    /// Geometric checks (joint anchor bounds) always run.
    ///
    /// Returns all warnings found. An empty vector means the mechanism passes
    /// all checks.
    #[must_use]
    pub fn validate(&self) -> Vec<super::DesignWarning> {
        super::validate::validate_mechanism(
            &self.parts,
            &self.joints,
            &self.tendons,
            self.print_profile.as_ref(),
        )
    }

    /// Generate MJCF XML for simulation.
    ///
    /// Each part is meshed at the given `resolution` (passed to
    /// [`Solid::mesh`](crate::Solid::mesh)). The generated XML embeds
    /// vertex/face data inline in `<mesh>` asset elements, integrates body
    /// mass/inertia at [`mass_cell_size`](Self::mass_cell_size) (default `1.0`
    /// mm), and emits `<option>` with [`timestep`](Self::timestep) (default
    /// `0.0005` s) and mm-scale gravity (`-9810 mm/s²`), matching
    /// [`to_model`](Self::to_model).
    ///
    /// # Panics
    ///
    /// Panics if `resolution` is not positive and finite.
    ///
    /// # Errors
    ///
    /// Returns [`MechanismError::PartMeshesTooCoarse`] if a part still meshes
    /// to fewer than 4 vertices after refining — MuJoCo rejects such a mesh,
    /// and rejects the whole file with it.
    pub fn to_mjcf(&self, resolution: f64) -> Result<String, MechanismError> {
        super::mjcf::generate(self, resolution)
    }

    /// World-frame origin of every part at the REFERENCE configuration.
    ///
    /// ★ The cheap answer to *"where does this part sit"*. The only other way
    /// is [`to_model`](Self::to_model) plus forward kinematics, which meshes
    /// every part — minutes on a large assembly, to recover a sum of anchors.
    ///
    /// A part hangs from the FIRST joint naming it as a child, and its origin
    /// is that joint's anchor plus its parent's. That is `to_model`'s body
    /// placement rule, and this does not merely copy it: the two are compared
    /// against sim-core's own forward kinematics by
    /// `reference_origins_agree_with_forward_kinematics`.
    ///
    /// ⚠ **Reference, not posed.** These are positions before any joint moves.
    /// Driving a joint carries its whole subtree and this knows nothing of it.
    ///
    /// ⚠ **Several joints to one parent are normal** — a prismatic and a
    /// revolute to the same parent is a cylindrical joint. The body is placed
    /// at the first joint's anchor and the rest are degrees of freedom on it.
    /// Two distinct PARENTS cannot happen here: `validate` refuses them.
    ///
    /// ## Translations only, and why that is exact rather than partial
    ///
    /// ★★★ A [`JointDef`] carries an anchor and an axis and **no
    /// orientation**, so nothing is rotated relative to its parent at the
    /// reference pose and `to_model` emits identity for every `body_quat`.
    /// Summing translations is the complete answer for this type, not an
    /// approximation of one — which is why this is safe to expose while
    /// `body_world_pose`, which walks a `Model` that CAN carry rotations,
    /// composes them.
    ///
    /// ⛔ Were a reference rotation ever added to `JointDef`, this would go
    /// quietly wrong. It is gated against an independent implementation rather
    /// than guarded by this paragraph, so that day it fails a test.
    ///
    /// # Errors
    ///
    /// [`MechanismError::PartNotReachable`] if a joint chain never reaches the
    /// world — a part that is its own ancestor. [`validate`] does not check for
    /// cycles, so such a mechanism builds happily and is caught here, as it is
    /// by [`to_model`](Self::to_model).
    ///
    /// [`validate`]: MechanismBuilder::validate
    pub fn reference_origins(&self) -> Result<HashMap<String, Vector3<f64>>, MechanismError> {
        // ⚠ `or_insert_with` keeps the FIRST joint naming a child, which is
        // what `to_model` does for both the parent link and the body offset.
        // Keeping the last would place bodies somewhere the model does not.
        let mut parent_of: HashMap<&str, (&str, Vector3<f64>)> = HashMap::new();
        for joint in &self.joints {
            parent_of
                .entry(joint.child())
                .or_insert_with(|| (joint.parent(), joint.anchor().coords));
        }

        let mut origins = HashMap::with_capacity(self.parts.len());
        for part in &self.parts {
            let mut here = Vector3::zeros();
            let mut cursor = part.name();
            let mut hops = 0_usize;
            while let Some(&(parent, anchor)) = parent_of.get(cursor) {
                here += anchor;
                if parent == "world" {
                    break;
                }
                cursor = parent;
                hops += 1;
                // A part that is its own ancestor would spin here forever.
                // `validate` checks duplicates, cross-references and orphans,
                // but not cycles.
                if hops > self.parts.len() {
                    return Err(MechanismError::PartNotReachable(part.name().to_owned()));
                }
            }
            origins.insert(part.name().to_owned(), here);
        }
        Ok(origins)
    }

    /// Generate collision shapes for cf-geometry.
    ///
    /// Returns `(part_name, Shape)` pairs in part declaration order.
    ///
    /// - [`ShapeMode::Sdf`](super::ShapeMode::Sdf): evaluates the implicit
    ///   field on a grid → `Shape::Sdf`. Fast, best for design iteration.
    /// - [`ShapeMode::Mesh`](super::ShapeMode::Mesh): meshes the field →
    ///   `Shape::TriangleMesh` with BVH. Accurate, best for final simulation.
    ///
    /// # Panics
    ///
    /// Panics if the resolution/tolerance in `mode` is not positive and finite.
    #[must_use]
    pub fn to_shapes(&self, mode: &super::ShapeMode) -> Vec<(String, cf_geometry::Shape)> {
        super::shapes::generate(self, mode)
    }

    /// Generate per-part meshes for 3D printing.
    ///
    /// Returns `(part_name, IndexedMesh)` pairs in part declaration order.
    /// If a [`PrintProfile`] is set, each part is shrunk
    /// by half the clearance so that mating surfaces have the required gap.
    ///
    /// # Panics
    ///
    /// Panics if `tolerance` is not positive and finite.
    #[must_use]
    pub fn to_stl_kit(&self, tolerance: f64) -> Vec<(String, cf_geometry::IndexedMesh)> {
        super::stl::generate(self, tolerance)
    }
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;
    use crate::{ActuatorKind, JointKind, Material, Solid, TendonWaypoint};

    // ── Helpers ─────────────────────────────────────────────────────

    // ── One parent per part ─────────────────────────────────────────

    /// ⛔⛔ The distinction this check turns on, pinned from BOTH sides,
    /// because getting it wrong in either direction is silent.
    ///
    /// Rejecting two PARENTS is the point: `to_model` keeps the first name it
    /// sees, so the second link vanishes and the body hangs somewhere other
    /// than where it was written.
    ///
    /// ⚠ Accepting two JOINTS on one parent matters just as much. A prismatic
    /// plus a revolute is a CYLINDRICAL JOINT, `to_model` emits both as
    /// degrees of freedom, and an earlier draft of this check counted joints
    /// instead of parents and rejected it —
    /// `the_mass_matrix_is_complete_for_welds_and_for_multi_joint_bodies`
    /// caught that.
    #[test]
    fn validate_refuses_two_parents_and_allows_a_cylindrical_joint() {
        let ball = |name: &str| Part::new(name, Solid::sphere(10.0), pla());
        let joint = |name: &str, parent: &str, kind: JointKind, at: f64| {
            JointDef::new(
                name,
                parent,
                "child",
                kind,
                Point3::new(at, 0.0, 0.0),
                Vector3::y(),
            )
        };

        // Two parents: refused, and it names both.
        let two_parents = Mechanism::builder("two parents")
            .part(ball("root"))
            .part(ball("other"))
            .part(ball("child"))
            .joint(joint("j0", "root", JointKind::Revolute, 10.0))
            .joint(joint("j1", "other", JointKind::Revolute, 90.0))
            .validate();
        let complaint = two_parents
            .iter()
            .find(|e| matches!(e, MechanismError::PartHasMultipleParents { .. }))
            .map(ToString::to_string)
            .unwrap();
        assert!(
            complaint.contains("child")
                && complaint.contains("\"root\"")
                && complaint.contains("\"other\""),
            "the refusal must name the part and both parents: {complaint}"
        );

        // Two joints, ONE parent: a cylindrical joint, and legitimate.
        let cylindrical = Mechanism::builder("cylindrical")
            .part(ball("root"))
            .part(ball("child"))
            .joint(joint("slide", "root", JointKind::Prismatic, 10.0))
            .joint(joint("twist", "root", JointKind::Revolute, 10.0))
            .validate();
        assert!(
            cylindrical.is_empty(),
            "several joints to one parent are a multi-DOF connection, not an \
             error: {cylindrical:?}"
        );
    }

    /// The refusal reaches `build`, which is where most callers meet it.
    #[test]
    #[should_panic(expected = "more than one parent")]
    fn build_panics_on_a_part_with_two_parents() {
        let ball = |name: &str| Part::new(name, Solid::sphere(10.0), pla());
        let _built = Mechanism::builder("two parents")
            .part(ball("root"))
            .part(ball("other"))
            .part(ball("child"))
            .joint(JointDef::new(
                "j0",
                "root",
                "child",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "j1",
                "other",
                "child",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::y(),
            ))
            .build();
    }

    fn pla() -> Material {
        Material::new("PLA", 1250.0)
    }

    fn palm_solid() -> Solid {
        Solid::cuboid(Vector3::new(18.0, 22.0, 4.0))
    }

    fn finger_solid() -> Solid {
        Solid::capsule(3.0, 12.0)
    }

    fn simple_two_part_builder() -> MechanismBuilder {
        Mechanism::builder("gripper")
            .part(Part::new("palm", palm_solid(), pla()))
            .part(Part::new("finger_1", finger_solid(), pla()))
            .joint(JointDef::new(
                "knuckle_1",
                "palm",
                "finger_1",
                JointKind::Revolute,
                Point3::new(10.0, 20.0, 0.0),
                Vector3::x(),
            ))
    }

    // ── 1. Bio-gripper builds successfully ──────────────────────────

    #[test]
    fn bio_gripper_builds() {
        let palm = palm_solid();
        let finger = finger_solid();
        let mat = pla();

        let mechanism = Mechanism::builder("bio_gripper")
            .part(Part::new("palm", palm, mat.clone()))
            .part(Part::new("finger_1", finger.clone(), mat.clone()))
            .part(Part::new("finger_2", finger, mat))
            .joint(
                JointDef::new(
                    "knuckle_1",
                    "palm",
                    "finger_1",
                    JointKind::Revolute,
                    Point3::new(10.0, 20.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.1, 1.8),
            )
            .joint(
                JointDef::new(
                    "knuckle_2",
                    "palm",
                    "finger_2",
                    JointKind::Revolute,
                    Point3::new(-10.0, 20.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.1, 1.8),
            )
            .tendon(
                TendonDef::new(
                    "flexor_1",
                    vec![
                        TendonWaypoint::new("palm", Point3::new(8.0, -10.0, 0.0)),
                        TendonWaypoint::new("palm", Point3::new(8.0, 18.0, 0.0)),
                        TendonWaypoint::new("finger_1", Point3::new(0.0, 5.0, 0.0)),
                        TendonWaypoint::new("finger_1", Point3::new(0.0, 20.0, 0.0)),
                    ],
                    1.5,
                )
                .with_stiffness(100.0)
                .with_damping(5.0),
            )
            .actuator(
                ActuatorDef::new("motor_1", "flexor_1", ActuatorKind::Motor, (-50.0, 50.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .print_profile(PrintProfile::new(0.3, 1.0, 2.0))
            .build();

        assert_eq!(mechanism.name(), "bio_gripper");
        assert_eq!(mechanism.parts().len(), 3);
        assert_eq!(mechanism.joints().len(), 2);
        assert_eq!(mechanism.tendons().len(), 1);
        assert_eq!(mechanism.actuators().len(), 1);
        assert!(mechanism.print_profile().is_some());
    }

    // ── 2. Getters return expected values ───────────────────────────

    #[test]
    fn getters_return_correct_values() {
        let mechanism = simple_two_part_builder().build();

        assert_eq!(mechanism.name(), "gripper");
        assert_eq!(mechanism.parts()[0].name(), "palm");
        assert_eq!(mechanism.parts()[1].name(), "finger_1");
        assert_eq!(mechanism.joints()[0].name(), "knuckle_1");
        assert!(mechanism.tendons().is_empty());
        assert!(mechanism.actuators().is_empty());
        assert!(mechanism.print_profile().is_none());
    }

    // ── 3. Channel auto-application ─────────────────────────────────

    #[test]
    fn channels_subtracted_on_build() {
        let mechanism = Mechanism::builder("channeled")
            .part(Part::new(
                "palm",
                Solid::cuboid(Vector3::new(20.0, 30.0, 10.0)),
                pla(),
            ))
            .part(Part::new("finger", finger_solid(), pla()))
            .joint(JointDef::new(
                "j",
                "palm",
                "finger",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .tendon(TendonDef::new(
                "flexor",
                vec![
                    TendonWaypoint::new("palm", Point3::new(8.0, -10.0, 0.0)),
                    TendonWaypoint::new("palm", Point3::new(8.0, 18.0, 0.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 5.0, 0.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 20.0, 0.0)),
                ],
                1.5,
            ))
            .build();

        // The channel centerline in the palm should now be void (positive).
        let palm = &mechanism.parts()[0];
        assert_eq!(palm.name(), "palm");
        for y in [-5.0, 0.0, 5.0, 10.0, 15.0] {
            let p = Point3::new(8.0, y, 0.0);
            let val = palm.solid().evaluate(&p);
            assert!(
                val > 0.0,
                "channel centerline at y={y} should be void, got {val}"
            );
        }

        // A point far from the channel should still be solid.
        let val = palm.solid().evaluate(&Point3::new(-5.0, 0.0, 0.0));
        assert!(
            val < 0.0,
            "point away from channel should be solid, got {val}"
        );
    }

    // ── 4. Single-part mechanism ────────────────────────────────────

    #[test]
    fn single_part_no_joints_is_valid() {
        let mechanism = Mechanism::builder("solo")
            .part(Part::new("body", Solid::sphere(5.0), pla()))
            .build();

        assert_eq!(mechanism.parts().len(), 1);
        assert!(mechanism.joints().is_empty());
    }

    // ── 5–8. Duplicate name errors ──────────────────────────────────

    #[test]
    fn duplicate_part_name() {
        let errors = Mechanism::builder("dup")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .part(Part::new("a", Solid::sphere(2.0), pla()))
            .validate();

        assert!(errors.contains(&MechanismError::DuplicatePart("a".into())));
    }

    #[test]
    fn duplicate_joint_name() {
        let errors = Mechanism::builder("dup")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .part(Part::new("b", Solid::sphere(1.0), pla()))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .validate();

        assert!(errors.contains(&MechanismError::DuplicateJoint("j".into())));
    }

    #[test]
    fn duplicate_tendon_name() {
        let wps = vec![
            TendonWaypoint::new("a", Point3::origin()),
            TendonWaypoint::new("a", Point3::new(0.0, 10.0, 0.0)),
        ];
        let errors = Mechanism::builder("dup")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .tendon(TendonDef::new("t", wps.clone(), 1.0))
            .tendon(TendonDef::new("t", wps, 1.0))
            .validate();

        assert!(errors.contains(&MechanismError::DuplicateTendon("t".into())));
    }

    #[test]
    fn duplicate_actuator_name() {
        let wps = vec![
            TendonWaypoint::new("a", Point3::origin()),
            TendonWaypoint::new("a", Point3::new(0.0, 10.0, 0.0)),
        ];
        let errors = Mechanism::builder("dup")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .tendon(TendonDef::new("t", wps, 1.0))
            .actuator(ActuatorDef::new(
                "act",
                "t",
                ActuatorKind::Motor,
                (-1.0, 1.0),
            ))
            .actuator(ActuatorDef::new(
                "act",
                "t",
                ActuatorKind::Motor,
                (-1.0, 1.0),
            ))
            .validate();

        assert!(errors.contains(&MechanismError::DuplicateActuator("act".into())));
    }

    // ── 9. Joint unknown parent ─────────────────────────────────────

    #[test]
    fn joint_unknown_parent() {
        let errors = Mechanism::builder("bad")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .joint(JointDef::new(
                "j",
                "nonexistent",
                "a",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .validate();

        assert!(errors.contains(&MechanismError::JointRefersToUnknownPart {
            joint: "j".into(),
            part: "nonexistent".into(),
        }));
    }

    // ── 10. Joint unknown child ─────────────────────────────────────

    #[test]
    fn joint_unknown_child() {
        let errors = Mechanism::builder("bad")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .joint(JointDef::new(
                "j",
                "a",
                "ghost",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .validate();

        assert!(errors.contains(&MechanismError::JointRefersToUnknownPart {
            joint: "j".into(),
            part: "ghost".into(),
        }));
    }

    // ── 11. Tendon unknown part ─────────────────────────────────────

    #[test]
    fn tendon_unknown_part() {
        let errors = Mechanism::builder("bad")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .tendon(TendonDef::new(
                "t",
                vec![
                    TendonWaypoint::new("a", Point3::origin()),
                    TendonWaypoint::new("missing", Point3::new(0.0, 10.0, 0.0)),
                ],
                1.0,
            ))
            .validate();

        assert!(errors.contains(&MechanismError::TendonRefersToUnknownPart {
            tendon: "t".into(),
            part: "missing".into(),
        }));
    }

    // ── 12. Actuator unknown tendon ─────────────────────────────────

    #[test]
    fn actuator_unknown_tendon() {
        let errors = Mechanism::builder("bad")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .actuator(ActuatorDef::new(
                "act",
                "nope",
                ActuatorKind::Motor,
                (-1.0, 1.0),
            ))
            .validate();

        assert!(
            errors.contains(&MechanismError::ActuatorRefersToUnknownTendon {
                actuator: "act".into(),
                tendon: "nope".into(),
            })
        );
    }

    // ── 13. Orphan part ─────────────────────────────────────────────

    #[test]
    fn orphan_part_detected() {
        let errors = Mechanism::builder("orphan")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .part(Part::new("b", Solid::sphere(1.0), pla()))
            .part(Part::new("c", Solid::sphere(1.0), pla()))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .validate();

        // "c" is orphaned — not referenced by any joint.
        assert!(errors.contains(&MechanismError::OrphanPart("c".into())));
        // "a" and "b" should NOT be orphaned.
        assert!(!errors.contains(&MechanismError::OrphanPart("a".into())));
        assert!(!errors.contains(&MechanismError::OrphanPart("b".into())));
    }

    // ── 13b. Unbounded parts are NOT a validation error ─────────────

    #[test]
    fn unbounded_part_passes_validation() {
        // An unbounded part (bare infinite plane) is still exportable via
        // to_shapes/to_mjcf/to_stl_kit, so it must NOT be rejected at build
        // time. `to_model` alone requires finite bounds (see its tests).
        let errors = Mechanism::builder("with_floor")
            .part(Part::new("floor", Solid::plane(Vector3::z(), 0.0), pla()))
            .validate();

        assert!(
            errors.is_empty(),
            "unbounded part should pass validation, got {errors:?}"
        );
    }

    // ── 14. Multiple errors collected ───────────────────────────────

    #[test]
    fn multiple_errors_collected() {
        let errors = Mechanism::builder("multi_err")
            .part(Part::new("a", Solid::sphere(1.0), pla()))
            .part(Part::new("a", Solid::sphere(1.0), pla())) // duplicate
            .part(Part::new("b", Solid::sphere(1.0), pla())) // orphan
            .joint(JointDef::new(
                "j",
                "a",
                "ghost",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            )) // unknown child
            .actuator(ActuatorDef::new("act", "nope", ActuatorKind::Motor, (-1.0, 1.0))) // unknown tendon
            .validate();

        // Should have at least 3 distinct errors.
        assert!(
            errors.len() >= 3,
            "expected multiple errors, got {}: {:?}",
            errors.len(),
            errors
        );
    }

    // ── 15. Print profile is optional ───────────────────────────────

    #[test]
    fn builds_without_print_profile() {
        let mechanism = simple_two_part_builder().build();
        assert!(mechanism.print_profile().is_none());
    }

    // ── Panic tests ─────────────────────────────────────────────────

    #[test]
    #[should_panic(expected = "mechanism name must not be empty")]
    fn empty_name_panics() {
        let _b = Mechanism::builder("");
    }

    #[test]
    #[should_panic(expected = "validation error")]
    fn build_panics_on_invalid() {
        // Joint references nonexistent parts.
        let _m = Mechanism::builder("bad")
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .build();
    }

    // ── Collision excludes, mass_cell_size, timestep, joint actuators ──

    #[test]
    fn builder_defaults_and_knobs() {
        let default_m = simple_two_part_builder().build();
        assert!(default_m.collision_excludes().is_empty());
        assert_eq!(
            default_m.mass_cell_size().to_bits(),
            super::super::model_builder::MASS_CELL_MM.to_bits()
        );
        assert_eq!(
            default_m.timestep().to_bits(),
            super::super::model_builder::TIMESTEP_S.to_bits()
        );

        let tuned = simple_two_part_builder()
            .exclude_collision("palm", "finger_1")
            .exclude_collision("finger_1", "palm") // symmetric duplicate -> deduplicated
            .exclude_collision("world", "finger_1")
            .mass_cell_size(4.0)
            .timestep(0.002)
            .build();
        assert_eq!(
            tuned.collision_excludes(),
            &[
                ("palm".to_owned(), "finger_1".to_owned()),
                ("world".to_owned(), "finger_1".to_owned()),
            ]
        );
        assert_eq!(tuned.mass_cell_size().to_bits(), 4.0_f64.to_bits());
        assert_eq!(tuned.timestep().to_bits(), 0.002_f64.to_bits());
    }

    #[test]
    fn validate_collision_exclude_unknown_part() {
        let errors = simple_two_part_builder()
            .exclude_collision("palm", "ghost")
            .validate();
        assert!(
            errors.contains(&MechanismError::CollisionExcludeRefersToUnknownPart {
                pair: ("palm".to_owned(), "ghost".to_owned()),
                part: "ghost".to_owned(),
            }),
            "expected CollisionExcludeRefersToUnknownPart, got {errors:?}"
        );
    }

    #[test]
    fn validate_joint_actuator_unknown_and_fixed() {
        let unknown_errors = simple_two_part_builder()
            .actuator(ActuatorDef::joint_velocity(
                "drive",
                "no_such_joint",
                10.0,
                (-100.0, 100.0),
            ))
            .validate();
        assert!(
            unknown_errors.contains(&MechanismError::ActuatorRefersToUnknownJoint {
                actuator: "drive".to_owned(),
                joint: "no_such_joint".to_owned(),
            }),
            "expected ActuatorRefersToUnknownJoint, got {unknown_errors:?}"
        );

        let fixed_errors = Mechanism::builder("welded")
            .part(Part::new("a", Solid::sphere(5.0), pla()))
            .part(Part::new("b", Solid::sphere(5.0), pla()))
            .joint(JointDef::new(
                "weld_ab",
                "a",
                "b",
                JointKind::Fixed,
                Point3::origin(),
                Vector3::z(),
            ))
            .actuator(ActuatorDef::on_joint(
                "bad_drive",
                "weld_ab",
                ActuatorKind::Motor,
                (-10.0, 10.0),
            ))
            .validate();
        assert!(
            fixed_errors.contains(&MechanismError::ActuatorTargetsFixedJoint {
                actuator: "bad_drive".to_owned(),
                joint: "weld_ab".to_owned(),
            }),
            "expected ActuatorTargetsFixedJoint, got {fixed_errors:?}"
        );

        let valid_errors = simple_two_part_builder()
            .actuator(ActuatorDef::joint_velocity(
                "knuckle_speed",
                "knuckle_1",
                15.0,
                (-100.0, 100.0),
            ))
            .validate();
        assert!(
            valid_errors.is_empty(),
            "unexpected errors: {valid_errors:?}"
        );
    }

    #[test]
    #[should_panic(expected = "collision exclude part names must not be empty")]
    fn exclude_collision_rejects_empty() {
        let _b = simple_two_part_builder().exclude_collision("", "palm");
    }

    #[test]
    #[should_panic(expected = "cannot pair \"palm\" with itself")]
    fn exclude_collision_rejects_self_pair() {
        let _b = simple_two_part_builder().exclude_collision("palm", "palm");
    }

    #[test]
    #[should_panic(expected = "mass_cell_size must be positive and finite")]
    fn mass_cell_size_rejects_invalid() {
        let _b = simple_two_part_builder().mass_cell_size(0.0);
    }

    #[test]
    #[should_panic(expected = "timestep must be positive and finite")]
    fn timestep_rejects_invalid() {
        let _b = simple_two_part_builder().timestep(f64::NAN);
    }
}
