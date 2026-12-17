//! Pluggable CAD / STEP backend seam.
//!
//! [`CadBackend`] decouples CortenForge's STEP import/export surface from any
//! specific B-rep kernel. The built-in `TruckCadBackend` (behind the `step`
//! Cargo feature) provides a default pure-Rust backend, while downstream
//! applications can plug in any external B-rep kernel or CAD translator
//! through the same trait without modifying `mesh-io`.

use std::path::Path;

use mesh_types::AttributedMesh;

use crate::error::{IoError, IoResult};

/// Controls how a [`CadBackend`] tessellates B-rep surfaces into triangles.
///
/// Fields default to `None`, delegating adaptive defaults to the backend.
/// Marked `#[non_exhaustive]` so additional meshing controls (e.g., maximum
/// edge length) can be added without breaking callers.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[non_exhaustive]
pub struct TessellationOptions {
    /// Maximum chordal deviation between a curved B-rep surface and its
    /// triangle approximation, in model length units. Must be finite and `> 0`.
    pub chord_tolerance: Option<f64>,

    /// Maximum angular deviation between adjacent facet normals, in radians.
    /// Must be finite and `> 0`.
    ///
    /// Chordal-only backends (such as the built-in `TruckCadBackend`) validate
    /// that this value is finite and strictly positive when supplied, then
    /// ignore it during tessellation.
    pub angle_tolerance_rad: Option<f64>,
}

impl TessellationOptions {
    /// Set [`Self::chord_tolerance`].
    #[must_use]
    pub const fn with_chord_tolerance(mut self, tolerance: f64) -> Self {
        self.chord_tolerance = Some(tolerance);
        self
    }

    /// Set [`Self::angle_tolerance_rad`].
    #[must_use]
    pub const fn with_angle_tolerance_rad(mut self, radians: f64) -> Self {
        self.angle_tolerance_rad = Some(radians);
        self
    }

    /// Validate that every specified tolerance is finite and strictly positive.
    ///
    /// # Errors
    ///
    /// Returns [`IoError::InvalidContent`] if any tolerance is `NaN`, infinite,
    /// or `<= 0.0`.
    pub fn validate(&self) -> IoResult<()> {
        if let Some(tol) = self.chord_tolerance
            && (!tol.is_finite() || tol <= 0.0)
        {
            return Err(IoError::invalid_content(format!(
                "chord_tolerance must be finite and positive, got {tol}"
            )));
        }
        if let Some(ang) = self.angle_tolerance_rad
            && (!ang.is_finite() || ang <= 0.0)
        {
            return Err(IoError::invalid_content(format!(
                "angle_tolerance_rad must be finite and positive, got {ang}"
            )));
        }
        Ok(())
    }
}

/// Pluggable CAD / STEP translation backend.
///
/// Implementations translate STEP (or other B-rep) files to and from
/// [`AttributedMesh`]. Returning [`AttributedMesh`] lets B-rep kernels preserve
/// analytical surface normals (`mesh.normals`) and named B-rep face / shell
/// regions (`mesh.face_groups`) across the CAD→simulation boundary.
///
/// Read-only backends only need to implement [`Self::name`] and
/// [`Self::load_step`]; [`Self::save_step`] defaults to returning
/// [`IoError::UnsupportedOperation`].
pub trait CadBackend: Send + Sync {
    /// Human-readable backend identifier (e.g. `"truck"`, `"custom-brep"`).
    fn name(&self) -> &str;

    /// Load and tessellate a STEP file into an [`AttributedMesh`].
    ///
    /// # Errors
    ///
    /// Returns [`IoError`] if the file cannot be read, cannot be parsed, or
    /// tessellation fails.
    fn load_step(&self, path: &Path, options: &TessellationOptions) -> IoResult<AttributedMesh>;

    /// Export an [`AttributedMesh`] to a STEP file.
    ///
    /// Defaults to [`IoError::UnsupportedOperation`] for read-only backends.
    ///
    /// # Errors
    ///
    /// Returns [`IoError`] if the backend does not support STEP export or if
    /// export fails.
    fn save_step(&self, _mesh: &AttributedMesh, _path: &Path) -> IoResult<()> {
        Err(IoError::UnsupportedOperation {
            backend: self.name().to_owned(),
            operation: "save_step",
        })
    }
}

/// Load a STEP file using an explicit [`CadBackend`].
///
/// Validates `options` before invoking `backend.load_step` so invalid
/// tolerances fail closed uniformly across all backends.
///
/// # Errors
///
/// Returns [`IoError`] if `options` is invalid or `backend.load_step` fails.
pub fn load_step_with<P: AsRef<Path>>(
    backend: &dyn CadBackend,
    path: P,
    options: &TessellationOptions,
) -> IoResult<AttributedMesh> {
    options.validate()?;
    backend.load_step(path.as_ref(), options)
}

/// Save an [`AttributedMesh`] to a STEP file using an explicit [`CadBackend`].
///
/// # Errors
///
/// Returns [`IoError`] if `backend.save_step` fails or is unsupported.
pub fn save_step_with<P: AsRef<Path>>(
    backend: &dyn CadBackend,
    mesh: &AttributedMesh,
    path: P,
) -> IoResult<()> {
    backend.save_step(mesh, path.as_ref())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use mesh_types::unit_cube;

    struct ReadOnlyMockBackend;

    impl CadBackend for ReadOnlyMockBackend {
        fn name(&self) -> &'static str {
            "mock-readonly"
        }

        fn load_step(
            &self,
            _path: &Path,
            _options: &TessellationOptions,
        ) -> IoResult<AttributedMesh> {
            let mut mesh = AttributedMesh::new(unit_cube());
            mesh.insert_face_group("body", (0..12).collect())
                .map_err(|e| IoError::invalid_content(e.to_string()))?;
            Ok(mesh)
        }
    }

    #[test]
    fn options_validate_rejects_non_positive_and_non_finite() {
        assert!(TessellationOptions::default().validate().is_ok());
        assert!(
            TessellationOptions::default()
                .with_chord_tolerance(0.05)
                .with_angle_tolerance_rad(0.1)
                .validate()
                .is_ok()
        );
        for bad in [0.0, -1e-3, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                TessellationOptions::default()
                    .with_chord_tolerance(bad)
                    .validate()
                    .is_err()
            );
            assert!(
                TessellationOptions::default()
                    .with_angle_tolerance_rad(bad)
                    .validate()
                    .is_err()
            );
        }
    }

    #[test]
    fn load_and_default_save_dispatch_through_trait() {
        let backend = ReadOnlyMockBackend;
        let opts = TessellationOptions::default().with_chord_tolerance(0.1);
        let mesh = load_step_with(&backend, "dummy.step", &opts).unwrap();
        assert_eq!(mesh.face_count(), 12);
        assert_eq!(mesh.face_group("body").unwrap().len(), 12);

        // Invalid options fail before backend runs.
        let bad_opts = TessellationOptions::default().with_chord_tolerance(f64::NAN);
        assert!(load_step_with(&backend, "dummy.step", &bad_opts).is_err());

        // Default save_step reports UnsupportedOperation with backend name.
        let err = save_step_with(&backend, &mesh, "out.step").unwrap_err();
        assert!(matches!(
            err,
            IoError::UnsupportedOperation {
                ref backend,
                operation: "save_step",
            } if backend == "mock-readonly"
        ));
    }
}
