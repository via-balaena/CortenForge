//! Headless, zero-Bevy Model Context Protocol (MCP) server over the
//! [`cortenforge`] SDK facade.
//!
//! `cf-mcp` exposes CortenForge's implicit SDF/CSG design kernel (`cf-design`),
//! mesh inspection/repair/conversion/printability/shell toolkit (`mesh`),
//! pure-Rust MuJoCo 4.1+ physics engine (`sim::mujoco`), and volumetric
//! soft-FEM exchange seam (`sim::soft`) over standard newline-delimited
//! JSON-RPC 2.0 on stdio.
//!
//! # Embedding & Custom Tools
//!
//! Downstream or private crates can embed [`McpServer`] directly and register
//! custom [`McpTool`] implementations alongside CortenForge's built-in tools:
//!
//! ```no_run
//! use cf_mcp::{McpServer, ServerConfig};
//!
//! let config = ServerConfig::new(".")?;
//! let server = McpServer::with_builtin_tools(config);
//! let stdin = std::io::stdin();
//! let stdout = std::io::stdout();
//! server.serve_io(stdin.lock(), stdout.lock())?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![forbid(unsafe_code)]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
#![warn(missing_docs)]
#![deny(clippy::iter_over_hash_type)]

pub mod protocol;
pub mod sandbox;
pub mod server;
pub mod tools;

pub use protocol::{
    CallToolResult, ContentItem, ERR_INTERNAL, ERR_INVALID_PARAMS, ERR_INVALID_REQUEST,
    ERR_METHOD_NOT_FOUND, ERR_PARSE, JsonRpcId, JsonRpcResponse, LATEST_PROTOCOL_VERSION, RpcError,
    SUPPORTED_PROTOCOL_VERSIONS, ToolDefinition, negotiate_protocol_version,
};
pub use sandbox::{DEFAULT_MAX_FILE_BYTES, SandboxError, WorkspaceRoot};
pub use server::{DEFAULT_MAX_LINE_BYTES, McpServer, ServerConfig};
pub use tools::{McpTool, ToolContext, ToolError, register_builtin_tools};

/// Parsed CLI intent for the `cf-mcp` binary.
#[derive(Debug)]
pub enum CliAction {
    /// Print usage text to `stderr` and exit with status 0.
    Help,
    /// Print crate version to `stderr` and exit with status 0.
    Version,
    /// Run the MCP stdio server with the validated configuration.
    Serve(ServerConfig),
}

/// Usage help text for the `cf-mcp` CLI binary.
#[must_use]
pub fn cli_usage() -> String {
    format!(
        "cf-mcp {} — Headless CortenForge MCP stdio server\n\
         \n\
         USAGE:\n\
         \tcf-mcp [--root <DIR>] [--max-line-bytes <BYTES>]\n\
         \n\
         OPTIONS:\n\
         \t--root <DIR>              Workspace root confining all file I/O (default: current working directory)\n\
         \t--max-line-bytes <BYTES>  Max JSON-RPC input line length in bytes (default: {DEFAULT_MAX_LINE_BYTES})\n\
         \t-V, --version             Print version and exit\n\
         \t-h, --help                Print this help and exit",
        env!("CARGO_PKG_VERSION"),
    )
}

/// Parse `cf-mcp` CLI arguments (`argv`, including program name at index 0).
///
/// # Errors
/// Returns a human-readable error message on unknown flags, missing flag
/// arguments, invalid integers, or an invalid `--root` directory.
pub fn parse_cli_args(args: impl IntoIterator<Item = String>) -> Result<CliAction, String> {
    let mut root: Option<std::path::PathBuf> = None;
    let mut max_line_bytes: Option<usize> = None;
    let mut iter = args.into_iter().skip(1);

    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(CliAction::Help),
            "-V" | "--version" => return Ok(CliAction::Version),
            "--root" => {
                let val = iter
                    .next()
                    .ok_or_else(|| "`--root` requires a directory argument".to_owned())?;
                root = Some(std::path::PathBuf::from(val));
            }
            "--max-line-bytes" => {
                let val = iter
                    .next()
                    .ok_or_else(|| "`--max-line-bytes` requires a byte count".to_owned())?;
                let parsed = val
                    .parse::<usize>()
                    .map_err(|e| format!("invalid `--max-line-bytes` value `{val}`: {e}"))?;
                max_line_bytes = Some(parsed);
            }
            other => {
                return Err(format!(
                    "unknown argument `{other}` (use `--help` for usage)"
                ));
            }
        }
    }

    let root_dir = match root {
        Some(r) => r,
        None => std::env::current_dir()
            .map_err(|e| format!("failed to read current working directory: {e}"))?,
    };
    let mut cfg = ServerConfig::new(root_dir).map_err(|e| e.to_string())?;
    if let Some(limit) = max_line_bytes {
        cfg = cfg.with_max_line_bytes(limit);
    }
    Ok(CliAction::Serve(cfg))
}

/// Run the default `cf-mcp` server over process `stdin` / `stdout` until EOF.
///
/// # Errors
/// Returns `std::io::Error` on stdio I/O failure.
pub fn run_stdio(config: ServerConfig) -> std::io::Result<()> {
    let server = McpServer::with_builtin_tools(config);
    let stdin = std::io::stdin();
    let stdout = std::io::stdout();
    server.serve_io(stdin.lock(), stdout.lock())
}
