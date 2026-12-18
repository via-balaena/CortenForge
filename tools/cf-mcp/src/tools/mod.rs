//! Pluggable MCP tool trait, execution context, and built-in CortenForge tool
//! registrations.

use serde_json::{Value, json};
use thiserror::Error;

use crate::sandbox::{SandboxError, WorkspaceRoot};
use crate::server::McpServer;

pub mod design;
pub mod mesh;
pub mod sim;
pub mod soft;

/// Errors returned by an [`McpTool::call`] invocation.
///
/// All tool errors are rendered to MCP clients as `CallToolResult { isError: true }`
/// so callers (including LLMs) receive structured diagnostics without tearing
/// down the stdio session.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum ToolError {
    /// Caller supplied invalid, missing, out-of-range, or non-finite arguments.
    #[error("invalid tool arguments: {0}")]
    InvalidInput(String),

    /// Filesystem sandboxing violation or I/O error.
    #[error("{0}")]
    Sandbox(#[from] SandboxError),

    /// Underlying CortenForge domain / kernel / simulation failure.
    #[error("{0}")]
    Execution(String),
}

/// Execution context passed to every [`McpTool::call`].
#[derive(Debug)]
pub struct ToolContext<'a> {
    root: &'a WorkspaceRoot,
    max_file_bytes: u64,
    registered_tools: Vec<String>,
}

impl<'a> ToolContext<'a> {
    pub(crate) const fn new(
        root: &'a WorkspaceRoot,
        max_file_bytes: u64,
        registered_tools: Vec<String>,
    ) -> Self {
        Self {
            root,
            max_file_bytes,
            registered_tools,
        }
    }

    /// Sandboxed workspace root confining all file I/O.
    #[must_use]
    pub const fn root(&self) -> &'a WorkspaceRoot {
        self.root
    }

    /// Maximum allowed byte length for text file reads (MJCF/URDF/JSON).
    #[must_use]
    pub const fn max_file_bytes(&self) -> u64 {
        self.max_file_bytes
    }

    /// Sorted names of all tools currently registered on the server.
    #[must_use]
    pub fn registered_tools(&self) -> &[String] {
        &self.registered_tools
    }
}

/// Trait implemented by every built-in or user-registered `cf-mcp` tool.
pub trait McpTool: Send + Sync {
    /// Unique tool identifier (e.g. `"mesh_inspect"`).
    fn name(&self) -> &str;

    /// Concise human-readable description shown to MCP clients.
    fn description(&self) -> &str;

    /// JSON Schema (`"type": "object"`) describing the expected `arguments`.
    fn input_schema(&self) -> Value;

    /// Execute the tool against `ctx` and validated JSON `args`.
    ///
    /// # Errors
    /// Returns [`ToolError`] on bad arguments, sandbox violations, or execution
    /// failures.
    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError>;
}

/// Register all 10 built-in headless CortenForge tools on `server`.
pub fn register_builtin_tools(server: &mut McpServer) {
    server.register_tool(Box::new(design::DesignSolidToMeshTool));
    server.register_tool(Box::new(mesh::MeshInspectTool));
    server.register_tool(Box::new(mesh::MeshRepairTool));
    server.register_tool(Box::new(mesh::MeshConvertTool));
    server.register_tool(Box::new(mesh::MeshPrintabilityTool));
    server.register_tool(Box::new(mesh::MeshShellTool));
    server.register_tool(Box::new(sim::SimInspectModelTool));
    server.register_tool(Box::new(sim::SimStepRolloutTool));
    server.register_tool(Box::new(soft::SoftTetMeshInspectTool));
    server.register_tool(Box::new(soft::SdkInfoTool));
}

// =============================================================================
// Shared validation & JSON serialization helpers
// =============================================================================

/// Deserialize tool arguments via `serde`, formatting failures cleanly as
/// [`ToolError::InvalidInput`].
pub(crate) fn parse_args<T: serde::de::DeserializeOwned>(args: Value) -> Result<T, ToolError> {
    serde_json::from_value(args).map_err(|e| ToolError::InvalidInput(e.to_string()))
}

/// Validate a finite floating-point argument.
pub(crate) fn require_finite(name: &str, val: f64) -> Result<f64, ToolError> {
    if val.is_finite() {
        Ok(val)
    } else {
        Err(ToolError::InvalidInput(format!(
            "`{name}` must be finite, got {val}"
        )))
    }
}

/// Validate a strictly positive finite floating-point argument.
pub(crate) fn require_pos_finite(name: &str, val: f64) -> Result<f64, ToolError> {
    if val.is_finite() && val > 0.0 {
        Ok(val)
    } else {
        Err(ToolError::InvalidInput(format!(
            "`{name}` must be finite and > 0, got {val}"
        )))
    }
}

/// Validate a non-negative finite floating-point argument.
pub(crate) fn require_non_neg_finite(name: &str, val: f64) -> Result<f64, ToolError> {
    if val.is_finite() && val >= 0.0 {
        Ok(val)
    } else {
        Err(ToolError::InvalidInput(format!(
            "`{name}` must be finite and >= 0, got {val}"
        )))
    }
}

/// Validate a finite 3-element vector.
pub(crate) fn require_vec3_finite(name: &str, v: [f64; 3]) -> Result<[f64; 3], ToolError> {
    if v.iter().all(|x| x.is_finite()) {
        Ok(v)
    } else {
        Err(ToolError::InvalidInput(format!(
            "`{name}` must contain only finite coordinates, got {v:?}"
        )))
    }
}

/// Validate a strictly positive finite 3-element vector.
pub(crate) fn require_vec3_pos_finite(name: &str, v: [f64; 3]) -> Result<[f64; 3], ToolError> {
    if v.iter().all(|x| x.is_finite() && *x > 0.0) {
        Ok(v)
    } else {
        Err(ToolError::InvalidInput(format!(
            "`{name}` must contain only finite values > 0, got {v:?}"
        )))
    }
}

/// Serialize a float to JSON, mapping non-finite values to explicit sentinel
/// strings (`"NaN"`, `"Infinity"`, `"-Infinity"`) so JSON output never silently
/// collapses non-finite diagnostics to `null`.
#[must_use]
pub(crate) fn json_f64(val: f64) -> Value {
    if val.is_finite() {
        json!(val)
    } else if val.is_nan() {
        Value::String("NaN".to_owned())
    } else if val.is_sign_positive() {
        Value::String("Infinity".to_owned())
    } else {
        Value::String("-Infinity".to_owned())
    }
}

/// Serialize a slice of `f64` values safely (preserving non-finite sentinels).
#[must_use]
pub(crate) fn json_f64_slice(vals: &[f64]) -> Value {
    Value::Array(vals.iter().copied().map(json_f64).collect())
}
