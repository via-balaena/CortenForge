//! Workspace-confined filesystem path sandboxing for `cf-mcp`.
//!
//! Every file-reading and file-writing MCP tool resolves user-supplied paths
//! through [`WorkspaceRoot`], preventing path traversal (`..`), NUL-byte
//! injection, symlink escape outside the configured root, and unbounded file
//! reads.

use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};

use thiserror::Error;

/// Maximum bytes read by default for text inputs (MJCF/URDF XML, JSON specs): 16 `MiB`.
pub const DEFAULT_MAX_FILE_BYTES: u64 = 16 * 1024 * 1024;

/// Errors returned when validating or resolving sandboxed workspace paths.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum SandboxError {
    /// The configured workspace root does not exist or is not a directory.
    #[error("invalid workspace root `{path}`: {reason}")]
    InvalidRoot {
        /// Configured root path.
        path: PathBuf,
        /// Human-readable reason.
        reason: String,
    },

    /// The caller supplied an empty path, NUL byte, or malformed path component.
    #[error("invalid path `{path}`: {reason}")]
    InvalidPath {
        /// Raw caller-supplied path string.
        path: String,
        /// Human-readable reason.
        reason: String,
    },

    /// The resolved path escapes the configured workspace root.
    #[error("path `{path}` escapes workspace root")]
    OutsideRoot {
        /// Raw caller-supplied path string.
        path: String,
    },

    /// Writing through an existing symlink is refused to prevent symlink escape.
    #[error("refusing to write through symlink `{path}`")]
    SymlinkWriteRejected {
        /// Raw caller-supplied path string.
        path: String,
    },

    /// The resolved target does not exist or is not a regular file.
    #[error("file `{path}` cannot be read: {reason}")]
    NotReadableFile {
        /// Raw caller-supplied path string.
        path: String,
        /// Human-readable reason.
        reason: String,
    },

    /// The target file exceeded the configured byte limit.
    #[error("file `{path}` exceeds maximum allowed size ({max_bytes} bytes)")]
    FileTooLarge {
        /// Raw caller-supplied path string.
        path: String,
        /// Configured maximum size in bytes.
        max_bytes: u64,
    },

    /// Underlying filesystem I/O failure.
    #[error("filesystem error for `{path}`: {source}")]
    Io {
        /// Raw caller-supplied path string.
        path: String,
        /// Underlying I/O error.
        #[source]
        source: std::io::Error,
    },
}

/// Canonical root directory confining all `cf-mcp` file I/O.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkspaceRoot {
    canonical_root: PathBuf,
}

impl WorkspaceRoot {
    /// Construct a [`WorkspaceRoot`] from an existing directory.
    ///
    /// # Errors
    /// Returns [`SandboxError::InvalidRoot`] if `root` does not exist, cannot
    /// be canonicalized, or is not a directory.
    pub fn new(root: impl AsRef<Path>) -> Result<Self, SandboxError> {
        let raw = root.as_ref();
        let canonical = fs::canonicalize(raw).map_err(|e| SandboxError::InvalidRoot {
            path: raw.to_path_buf(),
            reason: e.to_string(),
        })?;
        if !canonical.is_dir() {
            return Err(SandboxError::InvalidRoot {
                path: canonical,
                reason: "root path is not a directory".to_owned(),
            });
        }
        Ok(Self {
            canonical_root: canonical,
        })
    }

    /// Canonical filesystem path of the workspace root.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.canonical_root
    }

    /// Format a canonical path under this root as a workspace-relative string
    /// (with forward slashes) so tool outputs do not disclose host paths.
    #[must_use]
    pub fn relative_display(&self, canonical_path: &Path) -> String {
        let rel = canonical_path
            .strip_prefix(&self.canonical_root)
            .unwrap_or(canonical_path);
        rel.components()
            .filter_map(|c| match c {
                Component::Normal(s) => Some(s.to_string_lossy().into_owned()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("/")
    }

    /// Resolve an existing readable file path strictly inside this workspace root.
    ///
    /// Relative paths are resolved against [`Self::path`]. Lexical confinement
    /// is verified *before* any filesystem syscall so outside paths cannot be
    /// probed for existence or permissions. Symlinks are resolved via
    /// `fs::canonicalize` and rejected if their canonical target escapes the
    /// root.
    ///
    /// # Errors
    /// Returns [`SandboxError`] if `raw` is malformed, missing, not a regular
    /// file, or resolves outside [`Self::path`].
    pub fn resolve_read(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        validate_raw_path(raw)?;
        let candidate = self.lexical_confine(raw)?;
        let canonical =
            fs::canonicalize(&candidate).map_err(|e| SandboxError::NotReadableFile {
                path: raw.to_owned(),
                reason: e.to_string(),
            })?;
        if !canonical.starts_with(&self.canonical_root) {
            return Err(SandboxError::OutsideRoot {
                path: raw.to_owned(),
            });
        }
        let meta = fs::metadata(&canonical).map_err(|source| SandboxError::Io {
            path: raw.to_owned(),
            source,
        })?;
        if !meta.is_file() {
            return Err(SandboxError::NotReadableFile {
                path: raw.to_owned(),
                reason: "target is not a regular file".to_owned(),
            });
        }
        Ok(canonical)
    }

    /// Resolve a writable output file path strictly inside this workspace root.
    ///
    /// Creates missing intermediate subdirectories inside the root if needed
    /// after verifying lexical and canonical confinement within [`Self::path`].
    /// Refuses to overwrite an existing symlink, directory, FIFO, socket, or
    /// other non-regular file.
    ///
    /// # Errors
    /// Returns [`SandboxError`] if `raw` is malformed, resolves outside
    /// [`Self::path`], targets a symlink or non-regular file, or parent
    /// creation fails.
    pub fn resolve_write(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        validate_raw_path(raw)?;
        if raw.ends_with('/')
            || raw.ends_with('\\')
            || raw == "."
            || raw == ".."
            || raw.ends_with("/.")
            || raw.ends_with("/..")
            || raw.ends_with("\\.")
            || raw.ends_with("\\..")
        {
            return Err(SandboxError::InvalidPath {
                path: raw.to_owned(),
                reason: "output path must name a file, not a directory, `.`, or `..`".to_owned(),
            });
        }
        let candidate = self.lexical_confine(raw)?;

        // Extract and validate final filename component lexically.
        let file_name = candidate
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or_else(|| SandboxError::InvalidPath {
                path: raw.to_owned(),
                reason: "output path must end with a valid UTF-8 file name".to_owned(),
            })?;
        if file_name.is_empty() || file_name == "." || file_name == ".." {
            return Err(SandboxError::InvalidPath {
                path: raw.to_owned(),
                reason: "output path must name a file, not `.` or `..`".to_owned(),
            });
        }

        let parent = candidate
            .parent()
            .ok_or_else(|| SandboxError::InvalidPath {
                path: raw.to_owned(),
                reason: "output path has no parent directory".to_owned(),
            })?;
        let canonical_parent = self.ensure_confined_parent_dir(raw, parent)?;

        let final_path = canonical_parent.join(file_name);
        if let Ok(meta) = fs::symlink_metadata(&final_path) {
            if meta.file_type().is_symlink() {
                return Err(SandboxError::SymlinkWriteRejected {
                    path: raw.to_owned(),
                });
            }
            if meta.is_dir() {
                return Err(SandboxError::InvalidPath {
                    path: raw.to_owned(),
                    reason: "output path is an existing directory".to_owned(),
                });
            }
            if !meta.file_type().is_file() {
                return Err(SandboxError::InvalidPath {
                    path: raw.to_owned(),
                    reason: "output path is not a regular file".to_owned(),
                });
            }
        }
        Ok(final_path)
    }

    fn ensure_confined_parent_dir(
        &self,
        raw: &str,
        parent: &Path,
    ) -> Result<PathBuf, SandboxError> {
        // Walk upward to the deepest existing ancestor (without following
        // symlinks so dangling symlinks are caught explicitly), collecting
        // trailing non-existent components and rejecting any `..` / prefix /
        // root escape.
        let mut missing_tail: Vec<std::ffi::OsString> = Vec::new();
        let mut cursor = parent;
        while fs::symlink_metadata(cursor).is_err() {
            let mut comps = cursor.components();
            match comps.next_back() {
                Some(Component::Normal(part)) => {
                    missing_tail.push(part.to_os_string());
                    cursor = comps.as_path();
                }
                _ => {
                    return Err(SandboxError::OutsideRoot {
                        path: raw.to_owned(),
                    });
                }
            }
        }

        let ancestor_meta = fs::symlink_metadata(cursor).map_err(|source| SandboxError::Io {
            path: raw.to_owned(),
            source,
        })?;
        let canonical_ancestor = if ancestor_meta.file_type().is_symlink() {
            fs::canonicalize(cursor).map_err(|_| SandboxError::SymlinkWriteRejected {
                path: raw.to_owned(),
            })?
        } else {
            fs::canonicalize(cursor).map_err(|source| SandboxError::Io {
                path: raw.to_owned(),
                source,
            })?
        };
        if !canonical_ancestor.starts_with(&self.canonical_root) {
            return Err(SandboxError::OutsideRoot {
                path: raw.to_owned(),
            });
        }
        if !canonical_ancestor.is_dir() {
            return Err(SandboxError::InvalidPath {
                path: raw.to_owned(),
                reason: "parent path is not a directory".to_owned(),
            });
        }

        let mut target_parent = canonical_ancestor;
        for part in missing_tail.into_iter().rev() {
            target_parent.push(part);
        }
        if !target_parent.exists() {
            fs::create_dir_all(&target_parent).map_err(|source| SandboxError::Io {
                path: raw.to_owned(),
                source,
            })?;
        }
        let canonical_parent =
            fs::canonicalize(&target_parent).map_err(|source| SandboxError::Io {
                path: raw.to_owned(),
                source,
            })?;
        if !canonical_parent.starts_with(&self.canonical_root) {
            return Err(SandboxError::OutsideRoot {
                path: raw.to_owned(),
            });
        }
        Ok(canonical_parent)
    }

    /// Normalize `raw` purely lexically (no filesystem syscalls) and verify
    /// that the resulting path stays inside `self.canonical_root`.
    fn lexical_confine(&self, raw: &str) -> Result<PathBuf, SandboxError> {
        let p = Path::new(raw);
        if p.is_absolute() {
            let mut normalized = PathBuf::new();
            for comp in p.components() {
                match comp {
                    Component::Prefix(pref) => normalized.push(pref.as_os_str()),
                    Component::RootDir => normalized.push(comp.as_os_str()),
                    Component::CurDir => {}
                    Component::Normal(part) => normalized.push(part),
                    Component::ParentDir => {
                        if !normalized.pop() {
                            return Err(SandboxError::OutsideRoot {
                                path: raw.to_owned(),
                            });
                        }
                    }
                }
            }
            if !normalized.starts_with(&self.canonical_root) {
                return Err(SandboxError::OutsideRoot {
                    path: raw.to_owned(),
                });
            }
            return Ok(normalized);
        }

        let mut rel_parts: Vec<&std::ffi::OsStr> = Vec::new();
        for comp in p.components() {
            match comp {
                Component::CurDir => {}
                Component::Normal(part) => rel_parts.push(part),
                Component::ParentDir => {
                    if rel_parts.pop().is_none() {
                        return Err(SandboxError::OutsideRoot {
                            path: raw.to_owned(),
                        });
                    }
                }
                Component::RootDir | Component::Prefix(_) => {
                    return Err(SandboxError::OutsideRoot {
                        path: raw.to_owned(),
                    });
                }
            }
        }
        let mut out = self.canonical_root.clone();
        for part in rel_parts {
            out.push(part);
        }
        Ok(out)
    }

    /// Read a UTF-8 text file inside the workspace root with a strict byte limit.
    ///
    /// # Errors
    /// Returns [`SandboxError`] if the path escapes the root, exceeds
    /// `max_bytes`, is not valid UTF-8, or fails I/O.
    pub fn read_to_string_limited(
        &self,
        raw: &str,
        max_bytes: u64,
    ) -> Result<String, SandboxError> {
        let path = self.resolve_read(raw)?;
        let file = File::open(&path).map_err(|source| SandboxError::Io {
            path: raw.to_owned(),
            source,
        })?;
        let meta = file.metadata().map_err(|source| SandboxError::Io {
            path: raw.to_owned(),
            source,
        })?;
        if meta.len() > max_bytes {
            return Err(SandboxError::FileTooLarge {
                path: raw.to_owned(),
                max_bytes,
            });
        }
        let mut buf = Vec::new();
        let limit = max_bytes.saturating_add(1);
        file.take(limit)
            .read_to_end(&mut buf)
            .map_err(|source| SandboxError::Io {
                path: raw.to_owned(),
                source,
            })?;
        if (buf.len() as u64) > max_bytes {
            return Err(SandboxError::FileTooLarge {
                path: raw.to_owned(),
                max_bytes,
            });
        }
        String::from_utf8(buf).map_err(|e| SandboxError::InvalidPath {
            path: raw.to_owned(),
            reason: format!("file is not valid UTF-8: {e}"),
        })
    }
}

fn validate_raw_path(raw: &str) -> Result<(), SandboxError> {
    if raw.trim().is_empty() {
        return Err(SandboxError::InvalidPath {
            path: raw.to_owned(),
            reason: "path must not be empty".to_owned(),
        });
    }
    if raw.contains('\0') {
        return Err(SandboxError::InvalidPath {
            path: raw.to_owned(),
            reason: "path must not contain NUL bytes".to_owned(),
        });
    }
    Ok(())
}
