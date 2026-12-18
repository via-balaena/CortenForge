//! JSON-RPC 2.0 and Model Context Protocol (MCP) stdio wire types.
//!
//! Implements the core MCP tool-server surface (`initialize`,
//! `notifications/initialized`, `ping`, `tools/list`, `tools/call`) with zero
//! external async/network framework dependencies.

use std::borrow::Cow;

use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Latest MCP protocol version advertised by `cf-mcp`.
pub const LATEST_PROTOCOL_VERSION: &str = "2025-06-18";

/// MCP protocol versions accepted during `initialize` version negotiation.
pub const SUPPORTED_PROTOCOL_VERSIONS: &[&str] = &["2025-06-18", "2025-03-26", "2024-11-05"];

/// Standard JSON-RPC 2.0 parse error code.
pub const ERR_PARSE: i64 = -32700;
/// Standard JSON-RPC 2.0 invalid request code.
pub const ERR_INVALID_REQUEST: i64 = -32600;
/// Standard JSON-RPC 2.0 method not found code.
pub const ERR_METHOD_NOT_FOUND: i64 = -32601;
/// Standard JSON-RPC 2.0 invalid params code.
pub const ERR_INVALID_PARAMS: i64 = -32602;
/// Standard JSON-RPC 2.0 internal error code.
pub const ERR_INTERNAL: i64 = -32603;

/// JSON-RPC 2.0 request identifier (integer, string, or explicit `null`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum JsonRpcId {
    /// Signed 64-bit integer ID.
    Int(i64),
    /// Unsigned 64-bit integer ID (when > `i64::MAX`).
    Uint(u64),
    /// String ID.
    String(String),
    /// Explicit JSON `null` ID.
    Null,
}

/// JSON-RPC 2.0 error object.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RpcError {
    /// Standard JSON-RPC error code.
    pub code: i64,
    /// Human-readable error message.
    pub message: String,
    /// Optional structured error details.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub data: Option<Value>,
}

impl RpcError {
    /// Construct a JSON-RPC error with no extra `data`.
    #[must_use]
    pub fn new(code: i64, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            data: None,
        }
    }
}

/// Outgoing JSON-RPC 2.0 response envelope.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct JsonRpcResponse {
    /// Always `"2.0"`.
    pub jsonrpc: Cow<'static, str>,
    /// Echoed request ID (or `null` for parse / invalid-request errors).
    pub id: JsonRpcId,
    /// Successful response payload (mutually exclusive with `error`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<Value>,
    /// Error payload (mutually exclusive with `result`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<RpcError>,
}

impl JsonRpcResponse {
    /// Construct a successful JSON-RPC 2.0 response.
    #[must_use]
    pub const fn ok(id: JsonRpcId, result: Value) -> Self {
        Self {
            jsonrpc: Cow::Borrowed("2.0"),
            id,
            result: Some(result),
            error: None,
        }
    }

    /// Construct a JSON-RPC 2.0 error response.
    #[must_use]
    pub const fn err(id: JsonRpcId, error: RpcError) -> Self {
        Self {
            jsonrpc: Cow::Borrowed("2.0"),
            id,
            result: None,
            error: Some(error),
        }
    }
}

/// Parsed incoming JSON-RPC 2.0 message (either a request with an `id` or a
/// notification with `id == None`).
#[derive(Debug, Clone)]
pub(crate) struct IncomingMessage {
    pub(crate) id: Option<JsonRpcId>,
    pub(crate) method: String,
    pub(crate) params: Option<Value>,
}

/// Validate and parse a JSON-RPC 2.0 message value.
///
/// Distinguishes an omitted `"id"` (notification — returns `id: None`) from an
/// explicit `"id": null` (request — returns `id: Some(JsonRpcId::Null)`).
pub(crate) fn parse_incoming(value: Value) -> Result<IncomingMessage, (JsonRpcId, RpcError)> {
    let Value::Object(mut map) = value else {
        return Err((
            JsonRpcId::Null,
            RpcError::new(
                ERR_INVALID_REQUEST,
                "JSON-RPC message must be a JSON object (batch arrays are not supported)",
            ),
        ));
    };

    // Parse `id` first so invalid-request errors can echo valid IDs when present.
    let id = match map.remove("id") {
        None => None,
        Some(Value::Null) => Some(JsonRpcId::Null),
        Some(Value::String(s)) => Some(JsonRpcId::String(s)),
        Some(Value::Number(n)) => {
            if let Some(i) = n.as_i64() {
                Some(JsonRpcId::Int(i))
            } else if let Some(u) = n.as_u64() {
                Some(JsonRpcId::Uint(u))
            } else {
                return Err((
                    JsonRpcId::Null,
                    RpcError::new(
                        ERR_INVALID_REQUEST,
                        "JSON-RPC `id` number must be an integer",
                    ),
                ));
            }
        }
        Some(_) => {
            return Err((
                JsonRpcId::Null,
                RpcError::new(
                    ERR_INVALID_REQUEST,
                    "JSON-RPC `id` must be a string, integer, or null",
                ),
            ));
        }
    };
    let err_id = id.clone().unwrap_or(JsonRpcId::Null);

    match map.remove("jsonrpc") {
        Some(Value::String(v)) if v == "2.0" => {}
        _ => {
            return Err((
                err_id,
                RpcError::new(
                    ERR_INVALID_REQUEST,
                    "missing or invalid `jsonrpc`: expected \"2.0\"",
                ),
            ));
        }
    }

    let method = match map.remove("method") {
        Some(Value::String(m)) if !m.is_empty() => m,
        _ => {
            return Err((
                err_id,
                RpcError::new(
                    ERR_INVALID_REQUEST,
                    "missing or invalid `method`: expected a non-empty string",
                ),
            ));
        }
    };

    let params = match map.remove("params") {
        None | Some(Value::Null) => None,
        Some(p @ (Value::Object(_) | Value::Array(_))) => Some(p),
        Some(_) => {
            return Err((
                err_id,
                RpcError::new(
                    ERR_INVALID_REQUEST,
                    "`params` must be a JSON object, array, or omitted",
                ),
            ));
        }
    };

    Ok(IncomingMessage { id, method, params })
}

/// MCP tool metadata returned by `tools/list`.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ToolDefinition {
    /// Unique tool name (e.g. `"mesh_inspect"`).
    pub name: String,
    /// Human-readable description of what the tool does.
    pub description: String,
    /// JSON Schema describing the tool's argument object.
    pub input_schema: Value,
}

/// Single content item inside an MCP `tools/call` response.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase")]
pub enum ContentItem {
    /// Plain-text (or serialized JSON) payload.
    Text {
        /// Text content.
        text: String,
    },
}

/// MCP `tools/call` response payload.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CallToolResult {
    /// Human-readable content blocks.
    pub content: Vec<ContentItem>,
    /// Optional structured JSON result for programmatic MCP clients.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub structured_content: Option<Value>,
    /// `true` when tool execution failed (domain error, invalid input, etc.).
    pub is_error: bool,
}

impl CallToolResult {
    /// Build a successful tool result carrying both pretty text and `structuredContent`.
    #[must_use]
    pub fn ok(value: Value) -> Self {
        let text = serde_json::to_string_pretty(&value).unwrap_or_else(|_| value.to_string());
        Self {
            content: vec![ContentItem::Text { text }],
            structured_content: Some(value),
            is_error: false,
        }
    }

    /// Build a tool-level error result (`isError: true`).
    #[must_use]
    pub fn error(message: impl Into<String>) -> Self {
        Self {
            content: vec![ContentItem::Text {
                text: message.into(),
            }],
            structured_content: None,
            is_error: true,
        }
    }
}

/// Negotiate the MCP protocol version against [`SUPPORTED_PROTOCOL_VERSIONS`].
#[must_use]
pub fn negotiate_protocol_version(requested: Option<&str>) -> &'static str {
    if let Some(req) = requested {
        for &supported in SUPPORTED_PROTOCOL_VERSIONS {
            if supported == req {
                return supported;
            }
        }
    }
    LATEST_PROTOCOL_VERSION
}
