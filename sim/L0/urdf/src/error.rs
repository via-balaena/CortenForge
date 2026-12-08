//! Error types for URDF parsing and loading.

use thiserror::Error;

/// Errors that can occur during URDF parsing and loading.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum UrdfError {
    /// A document MuJoCo 3.5.0's XML reader (tinyxml2) refuses, in MuJoCo's
    /// words (sim-mjcf's [`sim_mjcf::xml`]): an element nested deeper than it
    /// takes among them.
    #[error("{0}")]
    Xml(sim_mjcf::xml::XmlError),

    /// A byte that is not UTF-8 in one of a URDF file's tags, refused at its
    /// element (sim-mjcf's [`sim_mjcf::xml::read_bytes`]; registry
    /// D-XML-NOT-UTF8: this crate's names are Rust strings, where MuJoCo
    /// 3.5.0 loads such a byte in a name and in what its URDF reader does not
    /// read). One where MuJoCo's XML reader drops it, a comment's, text's, …,
    /// is read past.
    #[error("{0}")]
    NotUtf8(sim_mjcf::xml::NotUtf8),

    /// A document MuJoCo 3.5.0's loader does not read as URDF, in its words
    /// (`xml.cc`): no root element ("XML root element not found"), a root that
    /// is neither `<robot>` nor `<mujoco>` ("Unrecognized XML model type:
    /// 'foo'"), a path naming no file (`ParseXML: Error opening file '…'`),
    /// an empty file (`ParseXML: empty file '…'`); or an MJCF
    /// document (root `<mujoco>`), which MuJoCo reads as MJCF and this crate
    /// does not (registry D-URDF-MJCF-ROOT: sim-mjcf reads it).
    #[error("{0}")]
    Document(String),

    /// quick-xml could not read what MuJoCo 3.5.0's XML reader accepted
    /// ([`sim_mjcf::xml::XmlRead::text`]): a fault of this crate's reading.
    #[error("XML parse error: {0}")]
    XmlParse(String),

    /// Missing required element.
    #[error("missing required element: {element} in {context}")]
    MissingElement {
        /// The missing element name.
        element: &'static str,
        /// Where the element was expected.
        context: String,
    },

    /// A sub-element MuJoCo 3.5.0's importer looks up by name, written twice
    /// (`FindSubElem`: "repeated element"), located at the first, where
    /// MuJoCo names it.
    #[error("repeated element: {element} in {context}{at}")]
    RepeatedElement {
        /// The repeated element's tag.
        element: &'static str,
        /// The element holding it.
        context: String,
        /// The first of them: its line and path in the document.
        at: sim_mjcf::Location,
    },

    /// Missing required attribute.
    #[error("missing required attribute: {attribute} on {element}")]
    MissingAttribute {
        /// The missing attribute name.
        attribute: &'static str,
        /// The element that should have the attribute.
        element: String,
    },

    /// Invalid attribute value.
    #[error("invalid value for {attribute} on {element}: {message}{at}")]
    InvalidAttribute {
        /// The attribute with the invalid value.
        attribute: &'static str,
        /// The element containing the attribute.
        element: String,
        /// Description of why the value is invalid.
        message: String,
        /// The element's line and path in the document, for `<compiler>`'s
        /// `angle`, `eulerseq` and `discardvisual`; none elsewhere.
        at: sim_mjcf::Location,
    },

    /// Unknown joint type.
    #[error("unknown joint type: {0}")]
    UnknownJointType(String),

    /// Reference to undefined link.
    #[error("reference to undefined link: {link_name} in joint {joint_name}")]
    UndefinedLink {
        /// The link name that was referenced.
        link_name: String,
        /// The joint that referenced it.
        joint_name: String,
    },

    /// Duplicate link name.
    #[error("duplicate link name: {0}")]
    DuplicateLink(String),

    /// Duplicate joint name.
    #[error("duplicate joint name: {0}")]
    DuplicateJoint(String),

    /// Kinematic loop detected.
    #[error("kinematic loop detected: {0}")]
    KinematicLoop(String),

    /// A joint whose child is the link named `world`, which MuJoCo 3.5.0's
    /// importer makes the world body: it refuses a moving joint there ("joint
    /// found in world body") and moves the world for a fixed one.
    #[error("joint {joint} enters link 'world': joint found in world body")]
    WorldChild {
        /// The joint whose child is `world`.
        joint: String,
    },

    /// No root link found.
    #[error("no root link found (every link is a joint's child, or there is none)")]
    NoRootLink,

    /// Multiple root links found.
    #[error("multiple root links found: {0:?}")]
    MultipleRootLinks(Vec<String>),

    /// Invalid inertia tensor (not positive semi-definite).
    #[error("invalid inertia tensor for link {link_name}: {message}")]
    InvalidInertia {
        /// The link with invalid inertia.
        link_name: String,
        /// Description of why the inertia is invalid.
        message: String,
    },

    /// Negative or zero mass.
    #[error("invalid mass for link {link_name}: {mass}")]
    InvalidMass {
        /// The link with invalid mass.
        link_name: String,
        /// The invalid mass value.
        mass: f64,
    },

    /// Invalid geometry (non-finite numeric field).
    #[error("invalid geometry for link {link_name}: {message}")]
    InvalidGeometry {
        /// The link with invalid geometry.
        link_name: String,
        /// Description of why the geometry is invalid.
        message: String,
    },

    /// The model the URDF converts to is refused by sim-mjcf, in its words: as
    /// MuJoCo 3.5.0's compiler refuses the model its importer builds (a moving
    /// body without mass, a tensor breaking the triangle, …), or where a
    /// divergence registered in `sim/L0/tests/assets/census/divergences.tsv`
    /// refuses what MuJoCo loads.
    #[error("the model is refused: {0}")]
    Model(#[source] sim_mjcf::MjcfError),

    /// A URDF's own `<mujoco>` section refused by sim-mjcf's reader, as
    /// MuJoCo 3.5.0's reader refuses it, in sim-mjcf's words. The section is
    /// checked alone as a one-section document, each start tag on its URDF
    /// line, so the line it names is the URDF's; the path is the section's.
    #[error("a <mujoco> section is refused: {0}")]
    Section(#[source] sim_mjcf::MjcfError),
}

impl UrdfError {
    /// Create a missing element error.
    pub fn missing_element(element: &'static str, context: impl Into<String>) -> Self {
        Self::MissingElement {
            element,
            context: context.into(),
        }
    }

    /// Create a missing attribute error.
    pub fn missing_attribute(attribute: &'static str, element: impl Into<String>) -> Self {
        Self::MissingAttribute {
            attribute,
            element: element.into(),
        }
    }

    /// Create an invalid attribute error.
    pub fn invalid_attribute(
        attribute: &'static str,
        element: impl Into<String>,
        message: impl Into<String>,
    ) -> Self {
        Self::InvalidAttribute {
            attribute,
            element: element.into(),
            message: message.into(),
            at: sim_mjcf::Location::default(),
        }
    }

    /// Create an undefined link error.
    pub fn undefined_link(link_name: impl Into<String>, joint_name: impl Into<String>) -> Self {
        Self::UndefinedLink {
            link_name: link_name.into(),
            joint_name: joint_name.into(),
        }
    }

    /// Create an invalid inertia error.
    pub fn invalid_inertia(link_name: impl Into<String>, message: impl Into<String>) -> Self {
        Self::InvalidInertia {
            link_name: link_name.into(),
            message: message.into(),
        }
    }

    /// Create an invalid mass error.
    pub fn invalid_mass(link_name: impl Into<String>, mass: f64) -> Self {
        Self::InvalidMass {
            link_name: link_name.into(),
            mass,
        }
    }

    /// Create an invalid geometry error.
    pub fn invalid_geometry(link_name: impl Into<String>, message: impl Into<String>) -> Self {
        Self::InvalidGeometry {
            link_name: link_name.into(),
            message: message.into(),
        }
    }
}

/// Result type for URDF operations.
pub type Result<T> = std::result::Result<T, UrdfError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_error_display() {
        let err = UrdfError::missing_element("inertial", "link 'base_link'");
        assert!(err.to_string().contains("inertial"));
        assert!(err.to_string().contains("base_link"));
    }

    #[test]
    fn test_missing_attribute() {
        let err = UrdfError::missing_attribute("name", "link");
        assert!(err.to_string().contains("name"));
        assert!(err.to_string().contains("link"));
    }

    #[test]
    fn test_invalid_attribute() {
        let err = UrdfError::invalid_attribute("xyz", "origin", "expected 3 values");
        assert!(err.to_string().contains("xyz"));
        assert!(err.to_string().contains("expected 3 values"));
    }

    #[test]
    fn test_undefined_link() {
        let err = UrdfError::undefined_link("missing_link", "joint1");
        assert!(err.to_string().contains("missing_link"));
        assert!(err.to_string().contains("joint1"));
    }
}
