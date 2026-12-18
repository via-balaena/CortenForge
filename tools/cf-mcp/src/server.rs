//! Stdio MCP server dispatching JSON-RPC 2.0 requests to registered
//! [`McpTool`] implementations.

use std::collections::BTreeMap;
use std::io::{BufRead, Write};
use std::path::PathBuf;

use serde_json::{Value, json};

use crate::protocol::{
    CallToolResult, ERR_INVALID_PARAMS, ERR_INVALID_REQUEST, ERR_METHOD_NOT_FOUND, ERR_PARSE,
    JsonRpcId, JsonRpcResponse, RpcError, ToolDefinition, negotiate_protocol_version,
    parse_incoming,
};
use crate::sandbox::{DEFAULT_MAX_FILE_BYTES, SandboxError, WorkspaceRoot};
use crate::tools::{McpTool, ToolContext, register_builtin_tools};

/// Default maximum JSON-RPC line length accepted over stdio (16 `MiB`).
pub const DEFAULT_MAX_LINE_BYTES: usize = 16 * 1024 * 1024;

/// Configuration for [`McpServer`].
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct ServerConfig {
    /// Workspace root confining all file-based tools.
    pub root: WorkspaceRoot,
    /// Maximum allowed bytes for a single JSON-RPC stdio line.
    pub max_line_bytes: usize,
    /// Maximum allowed bytes when reading text files (XML/JSON) from disk.
    pub max_file_bytes: u64,
    /// Server name reported in `initialize` (`serverInfo.name`).
    pub server_name: String,
    /// Server version reported in `initialize` (`serverInfo.version`).
    pub server_version: String,
}

impl ServerConfig {
    /// Construct a [`ServerConfig`] rooted at `root_dir`.
    ///
    /// # Errors
    /// Returns [`SandboxError::InvalidRoot`] if `root_dir` is not an existing
    /// directory.
    pub fn new(root_dir: impl Into<PathBuf>) -> Result<Self, SandboxError> {
        let root = WorkspaceRoot::new(root_dir.into())?;
        Ok(Self {
            root,
            max_line_bytes: DEFAULT_MAX_LINE_BYTES,
            max_file_bytes: DEFAULT_MAX_FILE_BYTES,
            server_name: "cf-mcp".to_owned(),
            server_version: env!("CARGO_PKG_VERSION").to_owned(),
        })
    }

    /// Override [`Self::max_line_bytes`] (clamped to at least 1024 bytes).
    #[must_use]
    pub fn with_max_line_bytes(mut self, max_line_bytes: usize) -> Self {
        self.max_line_bytes = max_line_bytes.max(1024);
        self
    }

    /// Override [`Self::max_file_bytes`] (clamped to at least 1024 bytes).
    #[must_use]
    pub fn with_max_file_bytes(mut self, max_file_bytes: u64) -> Self {
        self.max_file_bytes = max_file_bytes.max(1024);
        self
    }
}

/// Headless, zero-Bevy Model Context Protocol server over the `cortenforge` SDK.
///
/// Construct with [`McpServer::with_builtin_tools`] to expose CortenForge's
/// built-in design, mesh, printability, MuJoCo, and soft-FEM tools, or start
/// from [`McpServer::empty`] and register custom [`McpTool`]s via
/// [`McpServer::register_tool`].
pub struct McpServer {
    config: ServerConfig,
    tools: BTreeMap<String, Box<dyn McpTool>>,
}

impl std::fmt::Debug for McpServer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("McpServer")
            .field("root", &self.config.root.path())
            .field("tool_count", &self.tools.len())
            .finish()
    }
}

impl McpServer {
    /// Create an [`McpServer`] with no registered tools.
    #[must_use]
    pub const fn empty(config: ServerConfig) -> Self {
        Self {
            config,
            tools: BTreeMap::new(),
        }
    }

    /// Create an [`McpServer`] pre-populated with all built-in CortenForge tools.
    #[must_use]
    pub fn with_builtin_tools(config: ServerConfig) -> Self {
        let mut server = Self::empty(config);
        register_builtin_tools(&mut server);
        server
    }

    /// Register (or replace) a tool by [`McpTool::name`].
    ///
    /// Downstream or private crates can call this on a server built via
    /// [`Self::with_builtin_tools`] to expose domain-specific tools alongside
    /// the standard CortenForge suite.
    pub fn register_tool(&mut self, tool: Box<dyn McpTool>) {
        self.tools.insert(tool.name().to_owned(), tool);
    }

    /// Names of all registered tools in deterministic sorted order.
    #[must_use]
    pub fn tool_names(&self) -> Vec<&str> {
        self.tools.keys().map(String::as_str).collect()
    }

    /// Access the server's configuration.
    #[must_use]
    pub const fn config(&self) -> &ServerConfig {
        &self.config
    }

    /// Handle a single JSON-RPC 2.0 text line.
    ///
    /// Returns `None` for blank lines or JSON-RPC notifications (messages
    /// without `"id"`), and `Some(response)` for requests and parse errors.
    #[must_use]
    pub fn handle_json_line(&self, line: &str) -> Option<JsonRpcResponse> {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            return None;
        }
        match serde_json::from_str::<Value>(trimmed) {
            Ok(val) => self.handle_value(val),
            Err(err) => Some(JsonRpcResponse::err(
                JsonRpcId::Null,
                RpcError::new(ERR_PARSE, format!("JSON parse error: {err}")),
            )),
        }
    }

    /// Handle a parsed JSON-RPC 2.0 [`Value`].
    ///
    /// Returns `None` for notifications (no `"id"`).
    #[must_use]
    pub fn handle_value(&self, value: Value) -> Option<JsonRpcResponse> {
        let msg = match parse_incoming(value) {
            Ok(m) => m,
            Err((id, err)) => return Some(JsonRpcResponse::err(id, err)),
        };

        // Notifications (no `id`) must never produce a response.
        let id = msg.id?;

        let result = match msg.method.as_str() {
            "initialize" => self.handle_initialize(msg.params),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(self.handle_tools_list()),
            "tools/call" => self.handle_tools_call(msg.params),
            other => Err(RpcError::new(
                ERR_METHOD_NOT_FOUND,
                format!("unknown JSON-RPC method `{other}`"),
            )),
        };

        Some(match result {
            Ok(val) => JsonRpcResponse::ok(id, val),
            Err(err) => JsonRpcResponse::err(id, err),
        })
    }

    /// Serve newline-delimited JSON-RPC 2.0 messages from `reader` to `writer`
    /// until EOF.
    ///
    /// Enforces [`ServerConfig::max_line_bytes`] without unbounded buffering.
    ///
    /// # Errors
    /// Returns `std::io::Error` if reading from `reader` or writing/flushing
    /// `writer` fails.
    pub fn serve_io<R: BufRead, W: Write>(
        &self,
        mut reader: R,
        mut writer: W,
    ) -> std::io::Result<()> {
        let mut line_buf = Vec::new();
        loop {
            match read_line_limited(&mut reader, &mut line_buf, self.config.max_line_bytes)? {
                LineRead::Eof => break,
                LineRead::TooLong => {
                    let resp = JsonRpcResponse::err(
                        JsonRpcId::Null,
                        RpcError::new(
                            ERR_INVALID_REQUEST,
                            format!(
                                "request line exceeds maximum length ({} bytes)",
                                self.config.max_line_bytes
                            ),
                        ),
                    );
                    write_response(&mut writer, &resp)?;
                }
                LineRead::Line => {
                    let resp = match std::str::from_utf8(&line_buf) {
                        Ok(text) => self.handle_json_line(text),
                        Err(err) => Some(JsonRpcResponse::err(
                            JsonRpcId::Null,
                            RpcError::new(ERR_PARSE, format!("invalid UTF-8 input: {err}")),
                        )),
                    };
                    if let Some(resp) = resp {
                        write_response(&mut writer, &resp)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn handle_initialize(&self, params: Option<Value>) -> Result<Value, RpcError> {
        let requested_version = match params {
            None => None,
            Some(Value::Object(map)) => match map.get("protocolVersion") {
                None | Some(Value::Null) => None,
                Some(Value::String(s)) => Some(s.clone()),
                Some(_) => {
                    return Err(RpcError::new(
                        ERR_INVALID_PARAMS,
                        "`params.protocolVersion` must be a string",
                    ));
                }
            },
            Some(_) => {
                return Err(RpcError::new(
                    ERR_INVALID_PARAMS,
                    "`initialize` params must be a JSON object",
                ));
            }
        };

        let negotiated = negotiate_protocol_version(requested_version.as_deref());
        Ok(json!({
            "protocolVersion": negotiated,
            "capabilities": {
                "tools": {
                    "listChanged": false
                }
            },
            "serverInfo": {
                "name": self.config.server_name,
                "version": self.config.server_version
            },
            "instructions": "Headless CortenForge MCP server: implicit SDF/CSG design, mesh inspection/repair/conversion/shell/printability, pure-Rust MuJoCo rigid simulation, and volumetric soft-FEM exchange."
        }))
    }

    fn handle_tools_list(&self) -> Value {
        let defs: Vec<ToolDefinition> = self
            .tools
            .values()
            .map(|t| ToolDefinition {
                name: t.name().to_owned(),
                description: t.description().to_owned(),
                input_schema: t.input_schema(),
            })
            .collect();
        json!({ "tools": defs })
    }

    fn handle_tools_call(&self, params: Option<Value>) -> Result<Value, RpcError> {
        let Some(Value::Object(mut map)) = params else {
            return Err(RpcError::new(
                ERR_INVALID_PARAMS,
                "`tools/call` params must be a JSON object with `name`",
            ));
        };

        let name = match map.remove("name") {
            Some(Value::String(n)) if !n.is_empty() => n,
            _ => {
                return Err(RpcError::new(
                    ERR_INVALID_PARAMS,
                    "`tools/call` requires a non-empty string `name`",
                ));
            }
        };

        let arguments = match map.remove("arguments") {
            None | Some(Value::Null) => Value::Object(serde_json::Map::new()),
            Some(v @ Value::Object(_)) => v,
            Some(_) => {
                return Err(RpcError::new(
                    ERR_INVALID_PARAMS,
                    "`tools/call` `arguments` must be a JSON object",
                ));
            }
        };

        let Some(tool) = self.tools.get(&name) else {
            return Err(RpcError::new(
                ERR_INVALID_PARAMS,
                format!("unknown tool `{name}`"),
            ));
        };

        let tool_names: Vec<String> = self.tools.keys().cloned().collect();
        let ctx = ToolContext::new(&self.config.root, self.config.max_file_bytes, tool_names);
        let call_result = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            tool.call(&ctx, arguments)
        })) {
            Ok(Ok(val)) => CallToolResult::ok(val),
            Ok(Err(err)) => CallToolResult::error(err.to_string()),
            Err(payload) => {
                let msg = payload
                    .downcast_ref::<&str>()
                    .copied()
                    .or_else(|| payload.downcast_ref::<String>().map(String::as_str))
                    .unwrap_or("unexpected internal panic");
                CallToolResult::error(format!(
                    "execution error: tool `{name}` panicked internally: {msg}"
                ))
            }
        };

        serde_json::to_value(call_result).map_err(|e| {
            RpcError::new(
                crate::protocol::ERR_INTERNAL,
                format!("failed to serialize tool result: {e}"),
            )
        })
    }
}

enum LineRead {
    Eof,
    Line,
    TooLong,
}

fn read_line_limited<R: BufRead>(
    reader: &mut R,
    out: &mut Vec<u8>,
    max_bytes: usize,
) -> std::io::Result<LineRead> {
    out.clear();
    // Allow one extra byte while buffering so a CRLF line whose payload is
    // exactly `max_bytes` does not overflow before trailing `\r` is stripped.
    let buf_cap = max_bytes.saturating_add(1);
    let mut exceeded = false;
    let mut saw_any = false;

    loop {
        let chunk = match reader.fill_buf() {
            Ok(c) => c,
            Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(err) => return Err(err),
        };
        if chunk.is_empty() {
            if !saw_any {
                return Ok(LineRead::Eof);
            }
            if !exceeded && out.len() > max_bytes {
                exceeded = true;
                out.clear();
            }
            return Ok(if exceeded {
                LineRead::TooLong
            } else {
                LineRead::Line
            });
        }
        saw_any = true;

        if let Some(nl_pos) = chunk.iter().position(|&b| b == b'\n') {
            let segment = &chunk[..nl_pos];
            if !exceeded {
                if out.len().saturating_add(segment.len()) > buf_cap {
                    exceeded = true;
                    out.clear();
                } else {
                    out.extend_from_slice(segment);
                }
            }
            reader.consume(nl_pos + 1);
            if !exceeded {
                if out.last() == Some(&b'\r') {
                    out.pop();
                }
                if out.len() > max_bytes {
                    exceeded = true;
                    out.clear();
                }
            }
            return Ok(if exceeded {
                LineRead::TooLong
            } else {
                LineRead::Line
            });
        }

        let len = chunk.len();
        if !exceeded {
            if out.len().saturating_add(len) > buf_cap {
                exceeded = true;
                out.clear();
            } else {
                out.extend_from_slice(chunk);
            }
        }
        reader.consume(len);
    }
}

fn write_response<W: Write>(writer: &mut W, response: &JsonRpcResponse) -> std::io::Result<()> {
    serde_json::to_writer(&mut *writer, response).map_err(std::io::Error::other)?;
    writer.write_all(b"\n")?;
    writer.flush()
}
