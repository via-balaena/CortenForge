//! MJCF (MuJoCo XML Format) model loader for physics simulation.
//!
//! This crate parses [MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html)
//! (MuJoCo XML Format) files and converts them into simulation-ready types for use
//! with `sim-core`.
//!
//! # Features
//!
//! - Parse MJCF XML from files or strings
//! - Convert to MuJoCo-aligned Model/Data architecture
//! - Support for primitive collision shapes (sphere, box, capsule, plane, cylinder, ellipsoid)
//! - Support for mesh collision shapes (convex hull from embedded data or external files)
//! - Support for actuators (motors, position/velocity servos)
//! - Default class inheritance system
//! - Kinematic tree validation
//!
//! # Layer 0
//!
//! This is a Layer 0 crate with **zero Bevy dependencies**. It can be used in:
//!
//! - Headless training environments
//! - Hardware control systems
//! - Analysis tools
//! - Other game engines
//!
//! # Example
//!
//! ```
//! use sim_mjcf::load_model;
//!
//! // Load a simple model from MJCF
//! let mjcf = r#"
//!     <mujoco model="simple">
//!         <worldbody>
//!             <body name="base">
//!                 <geom type="sphere" size="0.1" mass="1.0"/>
//!             </body>
//!         </worldbody>
//!     </mujoco>
//! "#;
//!
//! let model = load_model(mjcf).expect("should parse");
//! assert_eq!(model.name, "simple");
//!
//! // Create simulation data
//! let mut data = model.make_data();
//!
//! // Step the simulation
//! for _ in 0..100 {
//!     data.step(&model).expect("step failed");
//! }
//! ```
//!
//! # Supported MJCF Elements
//!
//! ## Model Structure
//!
//! - `<mujoco model="...">` - Root element, model name parsing
//! - `<option>` - Global simulation options (gravity, timestep)
//! - `<default>` - Default parameter classes
//! - `<asset>` - Asset definitions (meshes, textures, materials)
//! - `<worldbody>` - Root of the body tree
//!
//! ## Bodies
//!
//! - `<body name="...">` - Hierarchical body definition
//! - `<inertial>` - Mass properties with pos, mass, diaginertia/fullinertia
//! - `<joint>` - Joint attached to body
//! - `<geom>` - Collision/visual geometry attached to body
//! - `<site>` - Marker/sensor attachment point
//!
//! ## Joints
//!
//! - `type="hinge"` - Single-axis rotation (revolute)
//! - `type="slide"` - Single-axis translation (prismatic)
//! - `type="ball"` - Ball-and-socket (spherical, 3 DOF)
//! - `type="free"` - 6 DOF floating joint
//! - `limited="true"`, `range="..."` - Position limits
//! - `damping`, `stiffness` - Joint dynamics
//!
//! ## Geometry
//!
//! - `<geom type="sphere" size="r"/>` - Sphere collision shape
//! - `<geom type="box" size="x y z"/>` - Box collision shape (half-extents)
//! - `<geom type="capsule" size="r l"/>` - Capsule collision shape
//! - `<geom type="cylinder" size="r l"/>` - Cylinder collision shape
//! - `<geom type="ellipsoid" size="rx ry rz"/>` - Ellipsoid collision shape
//! - `<geom type="plane" size="x y z"/>` - Infinite plane
//! - `<geom type="mesh" mesh="asset_name"/>` - Mesh collision shape (convex hull)
//!
//! ## Mesh Assets
//!
//! - `<mesh name="..." file="path.stl"/>` - Load mesh from an STL, OBJ, MSH or
//!   PLY file (also 3MF when the `threemf` feature is enabled)
//! - `<mesh name="..." file="..." content_type="model/stl"/>` - The file's
//!   format, read in place of its extension's
//! - `<mesh name="..." vertex="x y z ..."/>` - Embedded vertex data
//! - `<mesh name="..." builtin="sphere" params="2"/>` - A mesh MuJoCo 3.5.0
//!   generates: `sphere`, `hemisphere`, `supersphere`, `supertorus` or
//!   `plate` (at opt-level 0, a vertex can be a float's last bit off
//!   MuJoCo's); a `cone` or a `wedge`, which generate no faces, is refused
//!   unless its `face` is written
//! - `<mesh name="..." scale="sx sy sz"/>` - Scale factor for mesh vertices
//!
//! ## Actuators
//!
//! - `<motor>` - Direct torque/force actuator
//! - `<position>` - Position servo with PD control
//! - `<velocity>` - Velocity servo
//! - `<general>` - General actuator (limited support)
//!
//! ## Contact
//!
//! - `<contact>` - Contact pair filtering
//!
//! # MJB Binary Format
//!
//! When the `mjb` feature is enabled, this crate also saves and loads a parsed
//! model in a binary format of its own (bincode behind an `MJB1` header; it is
//! not MuJoCo's `.mjb`):
//!
//! ```ignore
//! use sim_mjcf::{parse_mjcf_str, load_mjb_file, save_mjb_file};
//!
//! // Parse MJCF and save as binary
//! let model = parse_mjcf_str("<mujoco><worldbody/></mujoco>").unwrap();
//! save_mjb_file(&model, "model.mjb").unwrap();
//!
//! // Later, load the binary format
//! let loaded = load_mjb_file("model.mjb").unwrap();
//! ```
//!
//! # Limitations
//!
//! - Composite bodies: only `type="cable"` is supported (all other types are deprecated in MuJoCo 3.4.0)
//!
//! # Optional features
//!
//! - `hfields` (default-on): PNG-source `<asset><hfield file="..."/>` height fields. Pulls
//!   the `image` crate. Disable via `default-features = false` for embedded / WASM
//!   builds; inline `elevation="..."` height fields and files in MuJoCo's own
//!   height-field format load either way.
//! - `threemf`: 3MF asset support for `<mesh file="..."/>` and a mesh
//!   `<flexcomp file="..."/>` (forwards to `mesh-io/threemf`).
//! - `mjb`: the binary model format above (not MuJoCo's `.mjb`).
//! - `serde`: derive Serialize/Deserialize on the public types. Deserializing
//!   a model, in any format, refuses a level of bodies and frames past 4096
//!   before reading it, as the `.mjb` readers do.
//!
//! # Coordinate System
//!
//! MJCF uses a right-handed coordinate system (Z-up by default) which matches
//! the CortenForge convention:
//!
//! - X: right
//! - Y: forward
//! - Z: up

#![cfg_attr(docsrs, feature(doc_cfg))]
#![deny(clippy::unwrap_used, clippy::expect_used)]
// Model construction must not depend on hash order (ledger L27). The lint
// sees a `for` loop over a hash map or set, not an iterator chain over one.
#![deny(clippy::iter_over_hash_type)]
#![warn(missing_docs)]
#![allow(
    clippy::missing_const_for_fn,
    clippy::module_name_repetitions,
    clippy::unnested_or_patterns,
    clippy::similar_names,
    clippy::must_use_candidate,
    clippy::missing_errors_doc,
    clippy::missing_panics_doc,
    clippy::unnecessary_wraps,
    clippy::redundant_closure_for_method_calls,
    clippy::should_implement_trait,
    clippy::items_after_statements,
    clippy::unnecessary_lazy_evaluations,
    clippy::needless_pass_by_value,
    clippy::map_unwrap_or,
    clippy::option_if_let_else,
    clippy::unused_self,
    clippy::redundant_pattern_matching,
    clippy::doc_markdown,
    clippy::cast_sign_loss,
    clippy::field_reassign_with_default,
    clippy::suboptimal_flops,
    clippy::derivable_impls,
    clippy::too_many_lines,
    clippy::too_many_arguments,
    clippy::struct_field_names,
    clippy::use_self
)]

mod actuator_spec;
mod builder;
mod defaults;
mod error;
mod include;
mod keywords;
#[cfg(feature = "mjb")]
mod mjb;
mod names;
mod parser;
mod stack;
mod types;
mod validation;
pub mod xml;

// Re-export main types
pub use error::{ElementKind, Location, MjcfError, Result, ValueCount};
pub use parser::parse_mjcf_str;
pub use types::{
    AngleUnit, CompositeGeom, CompositeJoint, CompositeShape, CompositeSite, CompositeType,
    EqualityKind, FlexcompDof, FlexcompType, FluidShape, InertiaFromGeom, MjcfActuator,
    MjcfActuatorType, MjcfBody, MjcfCamera, MjcfChildClass, MjcfClassedChild, MjcfCompiler,
    MjcfComposite, MjcfConeType, MjcfConnect, MjcfDefault, MjcfDistance, MjcfEquality,
    MjcfEqualityDefaults, MjcfFlag, MjcfFlexcomp, MjcfFlexcompPins, MjcfFrame, MjcfGeom,
    MjcfGeomDefaults, MjcfGeomType, MjcfInertial, MjcfIntegrator, MjcfItem, MjcfJacobianType,
    MjcfJoint, MjcfJointDefaults, MjcfJointEquality, MjcfJointType, MjcfLight, MjcfMaterial,
    MjcfMesh, MjcfMeshDefaults, MjcfModel, MjcfNumeric, MjcfOption, MjcfSensorDefaults, MjcfSite,
    MjcfSiteDefaults, MjcfSolverType, MjcfStatistic, MjcfTendon, MjcfTendonDefaults,
    MjcfTendonType, MjcfText, MjcfTexture, MjcfTextureType, MjcfTuple, MjcfTupleElement, MjcfWeld,
    Prefix, SpatialPathElement, TfAuto,
};
pub use validation::{ValidationResult, validate};

// MuJoCo-aligned Model conversion (primary API)
pub use builder::{load_model, load_model_from_file, model_from_mjcf};

// MuJoCo 3.5.0's principal moments and axes of a full inertia, which
// sim-urdf's converter takes for a link whose inertial origin turns.
pub use builder::eig3::full_inertia;

// MJB binary format support (requires "mjb" feature)
#[cfg(feature = "mjb")]
pub use mjb::{
    MJB_DECODE_LIMIT, MJB_HEADER_SIZE, MJB_MAGIC, MJB_VERSION, MjbHeader, is_mjb_bytes,
    is_mjb_file, load_mjb_bytes, load_mjb_file, load_mjb_reader, save_mjb_bytes, save_mjb_file,
    save_mjb_writer,
};

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    /// Test Model/Data API with a two-link arm.
    #[test]
    fn test_two_link_arm_model_data() {
        let mjcf = r#"
            <mujoco model="two_link_arm">
                <compiler angle="radian"/>
                <option gravity="0 0 -9.81"/>
                <worldbody>
                    <body name="base_link" pos="0 0 0.1">
                        <inertial pos="0 0 0" mass="5.0" diaginertia="0.5 0.5 0.5"/>
                        <geom type="box" size="0.1 0.1 0.05"/>
                        <body name="link1" pos="0 0 0.05">
                            <joint name="joint1" type="hinge" axis="0 1 0" limited="true" range="-3.14 3.14" damping="0.5"/>
                            <inertial pos="0 0 0.25" mass="1.0" diaginertia="0.1 0.1 0.01"/>
                            <geom type="capsule" size="0.05" fromto="0 0 0 0 0 0.5"/>
                            <body name="link2" pos="0 0 0.5">
                                <joint name="joint2" type="hinge" axis="0 1 0" limited="true" range="-2.0 2.0" damping="0.2"/>
                                <inertial pos="0 0 0.2" mass="0.5" diaginertia="0.05 0.05 0.005"/>
                                <geom type="sphere" size="0.08"/>
                            </body>
                        </body>
                    </body>
                </worldbody>
            </mujoco>
        "#;

        // Load into Model
        let model = load_model(mjcf).expect("should load");
        assert_eq!(model.name, "two_link_arm");

        // Create Data and step
        let mut data = model.make_data();
        data.forward(&model).expect("forward failed");

        // Verify structure
        assert!(model.nbody >= 3, "Should have at least 3 bodies");
        assert_eq!(model.njnt, 2, "Should have 2 joints");
    }

    /// Test error handling for invalid MJCF.
    #[test]
    fn test_invalid_mjcf() {
        // Missing mujoco element
        let result = parse_mjcf_str("<body name='test'/>");
        assert!(result.is_err());

        // Invalid joint type
        let result = parse_mjcf_str(
            r#"
            <mujoco model="test">
                <worldbody>
                    <body name="a">
                        <joint name="j" type="invalid"/>
                    </body>
                </worldbody>
            </mujoco>
        "#,
        );
        assert!(matches!(
            result,
            Err(MjcfError::InvalidKeyword { ref attribute, ref value, .. })
                if attribute == "type" && value == "invalid"
        ));
    }

    /// Test validation catches kinematic issues.
    #[test]
    fn test_validation_errors() {
        // Empty model (no bodies) - should validate fine
        let model = MjcfModel::new("test");
        let result = validate(&model);
        assert!(result.is_ok());
    }

    #[test]
    fn test_validate_wired_into_model_from_mjcf() {
        // Ingress gate test: duplicate body name should fail at load_model,
        // not produce a corrupt Model. Uses the parsed-XML path end-to-end.
        let mjcf = r#"
            <mujoco model="dup">
                <worldbody>
                    <body name="a"><geom type="sphere" size="0.1" mass="1.0"/></body>
                    <body name="a"><geom type="sphere" size="0.1" mass="1.0"/></body>
                </worldbody>
            </mujoco>
        "#;
        let result = load_model(mjcf);
        assert!(matches!(
            result,
            Err(MjcfError::DuplicateName { kind: ElementKind::Body, ref name, .. }) if name == "a"
        ));
    }

    #[test]
    fn test_anonymous_joint_in_anonymous_body_no_dup() {
        // Pre-fix bug: parser auto-filled anonymous joint names as
        // `{body.name}_joint{N}`. With multiple anonymous bodies (each
        // resetting joint_counter to 0), all anonymous joints became
        // `_joint0`, hitting validate()'s duplicate-joint guard and
        // failing load. Fix mirrors the anonymous-body convention:
        // when body.name is empty, leave joint.name empty too —
        // validation.rs:211 already exempts empty joint names.
        let mjcf = r#"
            <mujoco model="anon-chain">
                <worldbody>
                    <body pos="0 0 1">
                        <joint type="hinge" axis="0 1 0"/>
                        <geom type="box" size="0.1 0.05 0.025" mass="1"/>
                        <body pos="0.3 0 0">
                            <joint type="hinge" axis="0 1 0"/>
                            <geom type="box" size="0.08 0.04 0.02" mass="0.5"/>
                            <body pos="0.25 0 0">
                                <joint type="hinge" axis="0 1 0"/>
                                <geom type="box" size="0.06 0.03 0.015" mass="0.3"/>
                            </body>
                        </body>
                    </body>
                </worldbody>
            </mujoco>
        "#;
        let model = load_model(mjcf).expect("anonymous chain should load");
        assert_eq!(model.nv, 3, "Expected 3 hinge DOFs");
    }

    /// Test simple sphere body with Model/Data API.
    #[test]
    fn test_simple_sphere_model_data() {
        let mjcf = r#"
            <mujoco model="sphere">
                <worldbody>
                    <body name="ball" pos="0 0 1">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
            </mujoco>
        "#;

        let model = load_model(mjcf).expect("should load");
        assert_eq!(model.name, "sphere");

        let mut data = model.make_data();
        data.forward(&model).expect("forward failed");

        // Step a few times
        for _ in 0..10 {
            data.step(&model).expect("step failed");
        }
    }
}
