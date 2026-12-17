//! Neutral simulation field exchange types (`FieldResult`).
//!
//! [`FieldResult`] carries named scalar and 3-vector fields (e.g. von Mises
//! stress, displacement, temperature, contact pressure, material ID) between
//! solvers (`sim-soft`, external CAE / CFD / thermal kernels) and downstream
//! visualizers or post-processors (`cf-viewer`, PLY export) without coupling
//! either side to a specific solver implementation.

use std::collections::BTreeMap;

use nalgebra::Vector3;

use crate::{AttributedMesh, TetMesh};

#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

/// Mesh entity on which a [`FieldSeries`] is defined.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
#[non_exhaustive]
pub enum FieldLocation {
    /// One sample per mesh vertex.
    Vertex,
    /// One sample per surface triangle face.
    Face,
    /// One sample per volumetric cell (tetrahedron).
    Cell,
}

impl core::fmt::Display for FieldLocation {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Vertex => f.write_str("vertex"),
            Self::Face => f.write_str("face"),
            Self::Cell => f.write_str("cell"),
        }
    }
}

/// Payload of a [`FieldSeries`]: per-entity scalar or 3D vector values.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
#[non_exhaustive]
pub enum FieldValues {
    /// Scalar values (`f64`).
    Scalar(Vec<f64>),
    /// 3-component vector values (`Vector3<f64>`).
    Vector3(Vec<Vector3<f64>>),
}

impl FieldValues {
    /// Number of samples in this field.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        match self {
            Self::Scalar(v) => v.len(),
            Self::Vector3(v) => v.len(),
        }
    }

    /// Returns `true` if the field contains zero samples.
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Borrow the underlying scalar slice, if this is a [`Self::Scalar`] field.
    #[must_use]
    pub const fn as_scalar(&self) -> Option<&[f64]> {
        match self {
            Self::Scalar(v) => Some(v.as_slice()),
            Self::Vector3(_) => None,
        }
    }

    /// Borrow the underlying vector slice, if this is a [`Self::Vector3`] field.
    #[must_use]
    pub const fn as_vector3(&self) -> Option<&[Vector3<f64>]> {
        match self {
            Self::Scalar(_) => None,
            Self::Vector3(v) => Some(v.as_slice()),
        }
    }

    /// Returns the index of the first non-finite sample (`NaN` or `±inf`), if any.
    #[must_use]
    pub fn first_non_finite(&self) -> Option<usize> {
        match self {
            Self::Scalar(v) => v.iter().position(|x| !x.is_finite()),
            Self::Vector3(v) => v
                .iter()
                .position(|vec| !vec.x.is_finite() || !vec.y.is_finite() || !vec.z.is_finite()),
        }
    }

    /// Returns `true` when every sample (and every vector component) is finite.
    #[must_use]
    pub fn all_finite(&self) -> bool {
        self.first_non_finite().is_none()
    }
}

/// One named field series inside a [`FieldResult`].
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
#[non_exhaustive]
pub struct FieldSeries {
    /// Mesh entity on which each sample is defined.
    pub location: FieldLocation,
    /// Optional physical unit string (e.g. `"Pa"`, `"m"`, `"K"`, `"J/m^3"`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub unit: Option<String>,
    /// Per-entity sample values.
    pub values: FieldValues,
}

impl FieldSeries {
    /// Create a scalar [`FieldSeries`].
    #[must_use]
    pub const fn scalar(location: FieldLocation, values: Vec<f64>, unit: Option<String>) -> Self {
        Self {
            location,
            unit,
            values: FieldValues::Scalar(values),
        }
    }

    /// Create a 3-vector [`FieldSeries`].
    #[must_use]
    pub const fn vector3(
        location: FieldLocation,
        values: Vec<Vector3<f64>>,
        unit: Option<String>,
    ) -> Self {
        Self {
            location,
            unit,
            values: FieldValues::Vector3(values),
        }
    }
}

/// Validation error returned by [`FieldResult`] insertion, validation, or attachment.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum FieldError {
    /// Field name was empty.
    EmptyName,
    /// A sample value (or vector component / `f32` projection) was `NaN` or infinite.
    NonFiniteValue {
        /// Name of the offending field.
        name: String,
        /// Zero-based sample index.
        index: usize,
    },
    /// Sample count does not match the mesh's entity count at [`FieldLocation`].
    LengthMismatch {
        /// Name of the offending field.
        name: String,
        /// Declared entity location of the field.
        location: FieldLocation,
        /// Expected entity count on the target mesh.
        expected: usize,
        /// Actual sample count stored in the field.
        actual: usize,
    },
    /// A field's [`FieldLocation`] is not meaningful for the target mesh kind
    /// (for example, [`FieldLocation::Cell`] on a surface [`AttributedMesh`]).
    UnsupportedLocation {
        /// Name of the offending field.
        name: String,
        /// Unsupported location.
        location: FieldLocation,
        /// Description of the target mesh kind.
        context: &'static str,
    },
    /// A field's [`FieldValues`] variant is not supported by the target projection.
    UnsupportedValues {
        /// Name of the offending field.
        name: String,
        /// Description of the target operation.
        context: &'static str,
    },
    /// Two fields in a [`FieldResult`] expand to the same scalar output channel
    /// name (for example, a vector field `"u"` expanding to `"u_mag"` alongside
    /// a scalar field named `"u_mag"`).
    DuplicateChannelName {
        /// The colliding output channel name.
        channel: String,
    },
}

impl core::fmt::Display for FieldError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::EmptyName => f.write_str("field name must not be empty"),
            Self::NonFiniteValue { name, index } => {
                write!(f, "field `{name}` has non-finite value at index {index}")
            }
            Self::LengthMismatch {
                name,
                location,
                expected,
                actual,
            } => write!(
                f,
                "field `{name}` ({location}) has {actual} samples, expected {expected}"
            ),
            Self::UnsupportedLocation {
                name,
                location,
                context,
            } => write!(
                f,
                "field `{name}` has location `{location}`, which is unsupported for {context}"
            ),
            Self::UnsupportedValues { name, context } => write!(
                f,
                "field `{name}` has a value representation unsupported by {context}"
            ),
            Self::DuplicateChannelName { channel } => write!(
                f,
                "multiple fields in FieldResult expand to duplicate channel `{channel}`"
            ),
        }
    }
}

impl std::error::Error for FieldError {}

/// Neutral collection of named scalar and vector fields with solver metadata.
///
/// Uses `BTreeMap` throughout so iteration and serialization order are
/// deterministic across platforms.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(Serialize, Deserialize))]
#[non_exhaustive]
pub struct FieldResult {
    /// Named field series keyed by field name.
    pub fields: BTreeMap<String, FieldSeries>,
    /// Free-form string metadata (e.g. `"solver" => "sim-soft"`, `"step" => "16"`).
    #[cfg_attr(feature = "serde", serde(default))]
    pub metadata: BTreeMap<String, String>,
}

impl FieldResult {
    /// Create an empty [`FieldResult`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            fields: BTreeMap::new(),
            metadata: BTreeMap::new(),
        }
    }

    /// Insert a scalar field, rejecting empty names and non-finite values.
    ///
    /// # Errors
    ///
    /// Returns [`FieldError::EmptyName`] or [`FieldError::NonFiniteValue`].
    /// `self` is left unchanged on error.
    pub fn insert_scalar(
        &mut self,
        name: impl Into<String>,
        location: FieldLocation,
        values: Vec<f64>,
        unit: Option<String>,
    ) -> Result<(), FieldError> {
        let name = name.into();
        if name.is_empty() {
            return Err(FieldError::EmptyName);
        }
        let series = FieldSeries::scalar(location, values, unit);
        if let Some(index) = series.values.first_non_finite() {
            return Err(FieldError::NonFiniteValue { name, index });
        }
        self.fields.insert(name, series);
        Ok(())
    }

    /// Insert a 3-vector field, rejecting empty names and non-finite components.
    ///
    /// # Errors
    ///
    /// Returns [`FieldError::EmptyName`] or [`FieldError::NonFiniteValue`].
    /// `self` is left unchanged on error.
    pub fn insert_vector3(
        &mut self,
        name: impl Into<String>,
        location: FieldLocation,
        values: Vec<Vector3<f64>>,
        unit: Option<String>,
    ) -> Result<(), FieldError> {
        let name = name.into();
        if name.is_empty() {
            return Err(FieldError::EmptyName);
        }
        let series = FieldSeries::vector3(location, values, unit);
        if let Some(index) = series.values.first_non_finite() {
            return Err(FieldError::NonFiniteValue { name, index });
        }
        self.fields.insert(name, series);
        Ok(())
    }

    /// Look up a field series by name.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&FieldSeries> {
        self.fields.get(name)
    }

    /// Attach a metadata key/value pair.
    pub fn set_metadata(&mut self, key: impl Into<String>, value: impl Into<String>) {
        self.metadata.insert(key.into(), value.into());
    }

    /// Validate that every field in `self` has finite values, a supported
    /// location (`Vertex` or `Face`), and matching length for `mesh`.
    ///
    /// # Errors
    ///
    /// Returns the first [`FieldError`] encountered.
    pub fn validate_for_surface(&self, mesh: &AttributedMesh) -> Result<(), FieldError> {
        for (name, series) in &self.fields {
            if name.is_empty() {
                return Err(FieldError::EmptyName);
            }
            if let Some(index) = series.values.first_non_finite() {
                return Err(FieldError::NonFiniteValue {
                    name: name.clone(),
                    index,
                });
            }
            let expected = match series.location {
                FieldLocation::Vertex => mesh.vertex_count(),
                FieldLocation::Face => mesh.face_count(),
                FieldLocation::Cell => {
                    return Err(FieldError::UnsupportedLocation {
                        name: name.clone(),
                        location: FieldLocation::Cell,
                        context: "surface AttributedMesh",
                    });
                }
            };
            let actual = series.values.len();
            if actual != expected {
                return Err(FieldError::LengthMismatch {
                    name: name.clone(),
                    location: series.location,
                    expected,
                    actual,
                });
            }
        }
        Ok(())
    }

    /// Validate that every field in `self` has finite values, a supported
    /// location (`Vertex` or `Cell`), and matching length for `mesh`.
    ///
    /// # Errors
    ///
    /// Returns the first [`FieldError`] encountered.
    pub fn validate_for_tet_mesh(&self, mesh: &TetMesh) -> Result<(), FieldError> {
        for (name, series) in &self.fields {
            if name.is_empty() {
                return Err(FieldError::EmptyName);
            }
            if let Some(index) = series.values.first_non_finite() {
                return Err(FieldError::NonFiniteValue {
                    name: name.clone(),
                    index,
                });
            }
            let expected = match series.location {
                FieldLocation::Vertex => mesh.vertex_count(),
                FieldLocation::Cell => mesh.tet_count(),
                FieldLocation::Face => {
                    return Err(FieldError::UnsupportedLocation {
                        name: name.clone(),
                        location: FieldLocation::Face,
                        context: "volumetric TetMesh",
                    });
                }
            };
            let actual = series.values.len();
            if actual != expected {
                return Err(FieldError::LengthMismatch {
                    name: name.clone(),
                    location: series.location,
                    expected,
                    actual,
                });
            }
        }
        Ok(())
    }

    /// Project all [`FieldLocation::Vertex`] fields in `self` onto `mesh.extras`
    /// as `f32` per-vertex scalars so downstream viewers (`cf-viewer`, PLY)
    /// can render them directly.
    ///
    /// - [`FieldValues::Scalar`] fields are stored under `name`.
    /// - [`FieldValues::Vector3`] fields expand into four scalar channels:
    ///   `<name>_mag` (Euclidean norm), `<name>_x`, `<name>_y`, `<name>_z`.
    /// - [`FieldLocation::Face`] fields are validated for length/finiteness
    ///   and left unattached (surface extras are per-vertex).
    ///
    /// Validation, intra-`FieldResult` channel-collision checks, and `f64 → f32`
    /// finiteness checks complete before `mesh` is mutated, so `mesh` is
    /// untouched on any error. Pre-existing keys on `mesh.extras` with the same
    /// channel name are overwritten on success.
    ///
    /// # Errors
    ///
    /// Returns [`FieldError`] if validation against `mesh` fails, if two fields
    /// in `self` expand to the same channel name, or if any `f64 → f32`
    /// conversion (including vector norm) overflows to a non-finite `f32`.
    pub fn attach_to_surface(&self, mesh: &mut AttributedMesh) -> Result<(), FieldError> {
        self.validate_for_surface(mesh)?;

        let mut staged: BTreeMap<String, Vec<f32>> = BTreeMap::new();
        for (name, series) in &self.fields {
            if series.location != FieldLocation::Vertex {
                continue;
            }
            match &series.values {
                FieldValues::Scalar(vals) => {
                    let converted = convert_f64_slice_to_f32(name, vals)?;
                    insert_unique_channel(&mut staged, name.clone(), converted)?;
                }
                FieldValues::Vector3(vecs) => {
                    let mut mag = Vec::with_capacity(vecs.len());
                    let mut xs = Vec::with_capacity(vecs.len());
                    let mut ys = Vec::with_capacity(vecs.len());
                    let mut zs = Vec::with_capacity(vecs.len());
                    for (index, v) in vecs.iter().enumerate() {
                        let m = cast_finite_f32(name, index, v.norm())?;
                        let x = cast_finite_f32(name, index, v.x)?;
                        let y = cast_finite_f32(name, index, v.y)?;
                        let z = cast_finite_f32(name, index, v.z)?;
                        mag.push(m);
                        xs.push(x);
                        ys.push(y);
                        zs.push(z);
                    }
                    insert_unique_channel(&mut staged, format!("{name}_mag"), mag)?;
                    insert_unique_channel(&mut staged, format!("{name}_x"), xs)?;
                    insert_unique_channel(&mut staged, format!("{name}_y"), ys)?;
                    insert_unique_channel(&mut staged, format!("{name}_z"), zs)?;
                }
            }
        }

        for (key, values) in staged {
            mesh.extras.insert(key, values);
        }
        Ok(())
    }
}

/// Stage a channel into `staged`, failing closed on duplicate output names.
fn insert_unique_channel(
    staged: &mut BTreeMap<String, Vec<f32>>,
    channel: String,
    values: Vec<f32>,
) -> Result<(), FieldError> {
    if staged.contains_key(&channel) {
        return Err(FieldError::DuplicateChannelName { channel });
    }
    staged.insert(channel, values);
    Ok(())
}

/// Convert a finite `f64` to `f32`, rejecting overflow to non-finite `f32`.
// Truncation from f64 to f32 is the explicit PLY/viewer boundary conversion,
// guarded immediately by `is_finite()`.
#[allow(clippy::cast_possible_truncation)]
fn cast_finite_f32(name: &str, index: usize, value: f64) -> Result<f32, FieldError> {
    let out = value as f32;
    if !out.is_finite() {
        return Err(FieldError::NonFiniteValue {
            name: name.to_owned(),
            index,
        });
    }
    Ok(out)
}

/// Convert a slice of `f64` values to `Vec<f32>`, checking each result is finite.
fn convert_f64_slice_to_f32(name: &str, values: &[f64]) -> Result<Vec<f32>, FieldError> {
    let mut out = Vec::with_capacity(values.len());
    for (index, &v) in values.iter().enumerate() {
        out.push(cast_finite_f32(name, index, v)?);
    }
    Ok(out)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::{Point3, unit_cube};

    #[test]
    fn insert_rejects_empty_and_non_finite() {
        let mut res = FieldResult::new();
        assert_eq!(
            res.insert_scalar("", FieldLocation::Vertex, vec![1.0], None)
                .unwrap_err(),
            FieldError::EmptyName
        );
        assert_eq!(
            res.insert_scalar("s", FieldLocation::Vertex, vec![1.0, f64::NAN], None)
                .unwrap_err(),
            FieldError::NonFiniteValue {
                name: "s".to_owned(),
                index: 1,
            }
        );
        assert_eq!(
            res.insert_vector3(
                "v",
                FieldLocation::Vertex,
                vec![Vector3::new(0.0, f64::INFINITY, 0.0)],
                None
            )
            .unwrap_err(),
            FieldError::NonFiniteValue {
                name: "v".to_owned(),
                index: 0,
            }
        );
        assert!(res.fields.is_empty());
    }

    #[test]
    fn attach_to_surface_projects_scalar_and_vector_channels() {
        let mut mesh = AttributedMesh::new(unit_cube());
        let mut res = FieldResult::new();
        res.set_metadata("solver", "test-solver");
        res.insert_scalar(
            "temperature",
            FieldLocation::Vertex,
            vec![300.0; 8],
            Some("K".to_owned()),
        )
        .unwrap();
        res.insert_vector3(
            "disp",
            FieldLocation::Vertex,
            vec![Vector3::new(3.0, 4.0, 0.0); 8],
            Some("m".to_owned()),
        )
        .unwrap();
        res.insert_scalar("face_flux", FieldLocation::Face, vec![1.0; 12], None)
            .unwrap();

        res.attach_to_surface(&mut mesh).unwrap();
        assert_eq!(mesh.extras.get("temperature").unwrap().len(), 8);
        assert!((mesh.extras["disp_mag"][0] - 5.0).abs() < 1e-6);
        assert!((mesh.extras["disp_x"][0] - 3.0).abs() < 1e-6);
        assert!((mesh.extras["disp_y"][0] - 4.0).abs() < 1e-6);
        assert!((mesh.extras["disp_z"][0] - 0.0).abs() < 1e-6);
        assert!(!mesh.extras.contains_key("face_flux"));
    }

    #[test]
    fn attach_to_surface_rejects_f32_overflow_atomically() {
        let mut mesh = AttributedMesh::new(unit_cube());
        let mut res = FieldResult::new();
        res.insert_scalar("ok", FieldLocation::Vertex, vec![1.0; 8], None)
            .unwrap();
        res.insert_scalar("huge", FieldLocation::Vertex, vec![1e300; 8], None)
            .unwrap();

        let err = res.attach_to_surface(&mut mesh).unwrap_err();
        assert_eq!(
            err,
            FieldError::NonFiniteValue {
                name: "huge".to_owned(),
                index: 0,
            }
        );
        assert!(
            mesh.extras.is_empty(),
            "mesh must remain untouched when any field fails"
        );

        // Vector3 norm overflow in f32 (components fit f32, norm overflows) and f64
        for huge_vec in [
            Vector3::new(3.0e38, 3.0e38, 0.0),
            Vector3::new(1.0e200, 1.0e200, 0.0),
        ] {
            let mut vec_res = FieldResult::new();
            vec_res
                .insert_vector3("u", FieldLocation::Vertex, vec![huge_vec; 8], None)
                .unwrap();
            assert_eq!(
                vec_res.attach_to_surface(&mut mesh).unwrap_err(),
                FieldError::NonFiniteValue {
                    name: "u".to_owned(),
                    index: 0,
                }
            );
            assert!(mesh.extras.is_empty());
        }

        // Intra-FieldResult channel collision: vector "u" + scalar "u_mag"
        let mut colliding = FieldResult::new();
        colliding
            .insert_vector3(
                "u",
                FieldLocation::Vertex,
                vec![Vector3::new(1.0, 0.0, 0.0); 8],
                None,
            )
            .unwrap();
        colliding
            .insert_scalar("u_mag", FieldLocation::Vertex, vec![2.0; 8], None)
            .unwrap();
        assert_eq!(
            colliding.attach_to_surface(&mut mesh).unwrap_err(),
            FieldError::DuplicateChannelName {
                channel: "u_mag".to_owned(),
            }
        );
        assert!(mesh.extras.is_empty());
    }

    #[test]
    fn validate_for_surface_and_tet_mesh_checks_locations_and_lengths() {
        let surf = AttributedMesh::new(unit_cube());
        let tet = TetMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(0.0, 0.0, 1.0),
            ],
            vec![[0, 1, 2, 3]],
        )
        .unwrap();

        let mut cell_res = FieldResult::new();
        cell_res
            .insert_scalar(
                "psi",
                FieldLocation::Cell,
                vec![42.0],
                Some("Pa".to_owned()),
            )
            .unwrap();
        cell_res.validate_for_tet_mesh(&tet).unwrap();
        assert!(matches!(
            cell_res.validate_for_surface(&surf).unwrap_err(),
            FieldError::UnsupportedLocation {
                location: FieldLocation::Cell,
                ..
            }
        ));

        let mut face_res = FieldResult::new();
        face_res
            .insert_scalar("p", FieldLocation::Face, vec![1.0; 12], None)
            .unwrap();
        face_res.validate_for_surface(&surf).unwrap();
        assert!(matches!(
            face_res.validate_for_tet_mesh(&tet).unwrap_err(),
            FieldError::UnsupportedLocation {
                location: FieldLocation::Face,
                ..
            }
        ));

        let mut wrong_len = FieldResult::new();
        wrong_len
            .insert_scalar("u", FieldLocation::Vertex, vec![0.0; 3], None)
            .unwrap();
        assert_eq!(
            wrong_len.validate_for_tet_mesh(&tet).unwrap_err(),
            FieldError::LengthMismatch {
                name: "u".to_owned(),
                location: FieldLocation::Vertex,
                expected: 4,
                actual: 3,
            }
        );
        assert!(wrong_len.get("u").unwrap().values.as_scalar().is_some());
        assert!(wrong_len.get("u").unwrap().values.as_vector3().is_none());
        assert!(wrong_len.get("u").unwrap().values.all_finite());
        assert!(!wrong_len.get("u").unwrap().values.is_empty());
    }

    #[cfg(feature = "serde")]
    #[test]
    fn serde_round_trip() {
        let mut res = FieldResult::new();
        res.set_metadata("solver", "sim-soft");
        res.insert_scalar(
            "von_mises",
            FieldLocation::Cell,
            vec![12.5, 18.0],
            Some("Pa".to_owned()),
        )
        .unwrap();
        res.insert_vector3(
            "u",
            FieldLocation::Vertex,
            vec![Vector3::new(0.0, 0.1, -0.2)],
            Some("m".to_owned()),
        )
        .unwrap();

        let json = serde_json::to_string(&res).unwrap();
        let restored: FieldResult = serde_json::from_str(&json).unwrap();
        assert_eq!(restored, res);
    }
}
