//! End-to-end integration tests for the headless `cf-mcp` stdio MCP server.

#![allow(clippy::expect_used, clippy::unwrap_used, clippy::too_many_lines)]

use std::fmt::Write as _;
use std::fs;
use std::io::{Cursor, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

use cf_mcp::{
    CliAction, ERR_INVALID_PARAMS, ERR_INVALID_REQUEST, ERR_METHOD_NOT_FOUND, ERR_PARSE,
    JsonRpcResponse, LATEST_PROTOCOL_VERSION, McpServer, McpTool, SandboxError, ServerConfig,
    ToolContext, ToolError, WorkspaceRoot, cli_usage, parse_cli_args,
};
use serde_json::{Value, json};

static NEXT_TMP_ID: AtomicU64 = AtomicU64::new(0);

struct TempWorkspace {
    dir: PathBuf,
}

impl TempWorkspace {
    fn new(label: &str) -> Self {
        let id = NEXT_TMP_ID.fetch_add(1, Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("cf_mcp_test_{label}_{}_{id}", std::process::id()));
        drop(fs::remove_dir_all(&dir));
        fs::create_dir_all(&dir).expect("create temp workspace");
        Self { dir }
    }

    fn path(&self) -> &Path {
        &self.dir
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        drop(fs::remove_dir_all(&self.dir));
    }
}

fn call_tool(server: &McpServer, name: &str, arguments: &Value) -> Value {
    let resp = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": {
                "name": name,
                "arguments": arguments,
            }
        }))
        .expect("tools/call must return response");
    assert!(
        resp.error.is_none(),
        "unexpected JSON-RPC error calling `{name}`: {:?}",
        resp.error
    );
    resp.result.expect("result payload")
}

#[allow(clippy::needless_pass_by_value)]
fn call_tool_ok(server: &McpServer, name: &str, arguments: Value) -> Value {
    let res = call_tool(server, name, &arguments);
    assert_eq!(
        res["isError"],
        Value::Bool(false),
        "tool `{name}` returned error: {res}"
    );
    res["structuredContent"].clone()
}

#[allow(clippy::needless_pass_by_value)]
fn call_tool_err(server: &McpServer, name: &str, arguments: Value) -> String {
    let res = call_tool(server, name, &arguments);
    assert_eq!(
        res["isError"],
        Value::Bool(true),
        "expected tool `{name}` to return isError=true, got: {res}"
    );
    res["content"][0]["text"]
        .as_str()
        .expect("error text")
        .to_owned()
}

#[test]
fn mcp_protocol_lifecycle_errors_and_line_limits() {
    let ws = TempWorkspace::new("protocol");
    let cfg = ServerConfig::new(ws.path())
        .expect("config")
        .with_max_line_bytes(1024);
    let server = McpServer::with_builtin_tools(cfg);

    // 1. Initialize version negotiation: supported version echoed, unknown falls back to latest.
    let init_old = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "initialize",
            "params": { "protocolVersion": "2024-11-05" }
        }))
        .expect("init response");
    assert_eq!(
        init_old.result.as_ref().expect("result")["protocolVersion"],
        "2024-11-05"
    );

    let init_future = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": "init-2",
            "method": "initialize",
            "params": { "protocolVersion": "2099-01-01" }
        }))
        .expect("init response");
    assert_eq!(
        init_future.result.as_ref().expect("result")["protocolVersion"],
        LATEST_PROTOCOL_VERSION
    );

    // 2. Notifications (omitted `id`) produce zero response; explicit `id: null` produces response.
    assert!(
        server
            .handle_value(json!({
                "jsonrpc": "2.0",
                "method": "notifications/initialized"
            }))
            .is_none()
    );
    let ping_null = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": null,
            "method": "ping"
        }))
        .expect("explicit null id must respond");
    assert!(ping_null.error.is_none());

    // 3. tools/list returns all 10 built-in tools in sorted order with valid schemas.
    let list_resp = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "tools/list"
        }))
        .expect("tools/list");
    let tools = list_resp.result.expect("result")["tools"]
        .as_array()
        .expect("tools array")
        .clone();
    assert_eq!(tools.len(), 10);
    let names: Vec<&str> = tools
        .iter()
        .map(|t| t["name"].as_str().expect("name"))
        .collect();
    let mut sorted = names.clone();
    sorted.sort_unstable();
    assert_eq!(names, sorted);
    for t in &tools {
        assert_eq!(t["inputSchema"]["type"], "object");
        assert!(!t["description"].as_str().expect("desc").is_empty());
    }

    // 4. Standard JSON-RPC 2.0 errors.
    let parse_err = server.handle_json_line("{not json").expect("parse err");
    assert_eq!(parse_err.error.expect("err").code, ERR_PARSE);

    let batch_err = server.handle_json_line("[]").expect("batch err");
    assert_eq!(batch_err.error.expect("err").code, ERR_INVALID_REQUEST);

    let bad_ver = server
        .handle_value(json!({ "jsonrpc": "1.0", "id": 4, "method": "ping" }))
        .expect("bad version");
    assert_eq!(bad_ver.error.expect("err").code, ERR_INVALID_REQUEST);

    let bad_id = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": [1], "method": "ping" }))
        .expect("bad id");
    assert_eq!(bad_id.error.expect("err").code, ERR_INVALID_REQUEST);

    let unknown_method = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": 5, "method": "no/such/method" }))
        .expect("unknown method");
    assert_eq!(
        unknown_method.error.expect("err").code,
        ERR_METHOD_NOT_FOUND
    );

    let unknown_tool = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": { "name": "nonexistent_tool", "arguments": {} }
        }))
        .expect("unknown tool");
    assert_eq!(unknown_tool.error.expect("err").code, ERR_INVALID_PARAMS);

    let bad_args = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 7,
            "method": "tools/call",
            "params": { "name": "sdk_info", "arguments": [1, 2, 3] }
        }))
        .expect("bad args");
    assert_eq!(bad_args.error.expect("err").code, ERR_INVALID_PARAMS);

    // 5. Overlong line in serve_io returns ERR_INVALID_REQUEST without OOM, then processes next line.
    let huge_line = format!(
        "{{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"{}\"}}\n",
        "a".repeat(2048)
    );
    let follow_up = "{\"jsonrpc\":\"2.0\",\"id\":9,\"method\":\"ping\"}\n";
    let input = format!("\n{huge_line}{follow_up}");
    let mut out = Vec::new();
    server
        .serve_io(Cursor::new(input.as_bytes()), &mut out)
        .expect("serve_io");
    let out_str = String::from_utf8(out).expect("utf8");
    let lines: Vec<&str> = out_str.lines().collect();
    assert_eq!(lines.len(), 2);
    let r1: Value = serde_json::from_str(lines[0]).expect("json line 0");
    assert_eq!(r1["error"]["code"], ERR_INVALID_REQUEST);
    let r2: Value = serde_json::from_str(lines[1]).expect("json line 1");
    assert_eq!(r2["id"], 9);
    assert!(r2["result"].is_object());
}

#[test]
fn sandbox_blocks_traversal_nul_oversize_and_symlinks() {
    let ws = TempWorkspace::new("sandbox_root");
    let outside = TempWorkspace::new("sandbox_outside");
    let secret = outside.path().join("secret.txt");
    fs::write(&secret, "<mujoco><worldbody/></mujoco>").expect("write secret");

    let cfg = ServerConfig::new(ws.path())
        .expect("config")
        .with_max_file_bytes(1024);
    let server = McpServer::with_builtin_tools(cfg);

    // Traversal `..` blocked on read & write.
    let err_read = call_tool_err(&server, "mesh_inspect", json!({ "path": "../escape.stl" }));
    assert!(
        err_read.contains("escapes") || err_read.contains("cannot be read"),
        "unexpected error: {err_read}"
    );
    let err_write = call_tool_err(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": { "op": "sphere", "radius": 2.0 },
            "tolerance": 0.5,
            "output_path": "../escape.stl"
        }),
    );
    assert!(
        err_write.contains("escapes"),
        "unexpected error: {err_write}"
    );

    // Absolute path outside root blocked.
    let err_abs = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "path": secret.display().to_string() }),
    );
    assert!(err_abs.contains("escapes"), "unexpected error: {err_abs}");

    // NUL byte blocked.
    let err_nul = call_tool_err(&server, "mesh_inspect", json!({ "path": "a\0b.stl" }));
    assert!(err_nul.contains("NUL"), "unexpected error: {err_nul}");

    // Oversized text file blocked.
    let big_xml = ws.path().join("big.xml");
    fs::write(&big_xml, "x".repeat(2048)).expect("write big xml");
    let err_big = call_tool_err(&server, "sim_inspect_model", json!({ "path": "big.xml" }));
    assert!(
        err_big.contains("exceeds maximum"),
        "unexpected error: {err_big}"
    );

    // Symlink escaping root blocked on both read and write (Unix).
    #[cfg(unix)]
    {
        let link_path = ws.path().join("escape_link.xml");
        std::os::unix::fs::symlink(&secret, &link_path).expect("create symlink");
        let err_sym_read = call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "path": "escape_link.xml" }),
        );
        assert!(
            err_sym_read.contains("escapes"),
            "unexpected symlink read error: {err_sym_read}"
        );

        let mesh_link = ws.path().join("escape_out.stl");
        std::os::unix::fs::symlink(outside.path().join("pwn.stl"), &mesh_link)
            .expect("create out symlink");
        let err_sym_write = call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({
                "solid": { "op": "sphere", "radius": 2.0 },
                "tolerance": 0.5,
                "output_path": "escape_out.stl"
            }),
        );
        assert!(
            err_sym_write.contains("symlink"),
            "unexpected symlink write error: {err_sym_write}"
        );
    }
}

#[test]
fn design_mesh_repair_convert_printability_and_shell_pipeline() {
    let ws = TempWorkspace::new("mesh_pipeline");
    let server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("config"));

    // 1. sdk_info
    let info = call_tool_ok(&server, "sdk_info", json!({}));
    assert_eq!(info["headless"], true);
    assert_eq!(info["bevy_free"], true);
    assert_eq!(
        info["registered_tools"].as_array().expect("tools").len(),
        10
    );

    // 2. design_solid_to_mesh: CSG block minus bore cylinder, exported to STL & dual-contouring OBJ.
    let designed = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "subtract",
                "a": {
                    "op": "smooth_union",
                    "a": { "op": "cuboid", "half_extents": [10.0, 10.0, 6.0] },
                    "b": {
                        "op": "translate",
                        "offset": [0.0, 0.0, 4.0],
                        "child": { "op": "sphere", "radius": 5.0 }
                    },
                    "k": 1.0
                },
                "b": { "op": "cylinder", "radius": 3.0, "half_height": 12.0 }
            },
            "tolerance": 1.5,
            "mesher": "marching_cubes",
            "output_path": "out/part.stl"
        }),
    );
    assert!(designed["face_count"].as_u64().expect("faces") > 50);
    assert_eq!(designed["is_watertight"], true);
    assert!(ws.path().join("out/part.stl").is_file());

    // Dual contouring & transform/domain ops coverage.
    let dc = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "rotate_xyz",
                "angles_deg": [0.0, 0.0, 45.0],
                "child": {
                    "op": "scale",
                    "factor": 1.2,
                    "child": {
                        "op": "round",
                        "radius": 0.5,
                        "child": { "op": "capsule", "radius": 3.0, "half_height": 4.0 }
                    }
                }
            },
            "tolerance": 1.5,
            "mesher": "dual_contouring"
        }),
    );
    assert!(dc["face_count"].as_u64().expect("dc faces") > 20);

    // Voxel budget DoS guard rejects tiny tolerance cleanly.
    let err_dos = call_tool_err(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": { "op": "cuboid", "half_extents": [100.0, 100.0, 100.0] },
            "tolerance": 0.01
        }),
    );
    assert!(
        err_dos.contains("budget") || err_dos.contains("safety limit"),
        "expected voxel guard error, got: {err_dos}"
    );

    // 3. mesh_inspect on generated STL.
    let inspected = call_tool_ok(&server, "mesh_inspect", json!({ "path": "out/part.stl" }));
    assert_eq!(inspected["report"]["is_watertight"], true);
    assert!(inspected["obb"].is_object());

    // 4. mesh_convert: STL -> PLY (ASCII) -> 3MF, plus OBJ -> OBJ preserving face groups.
    let conv_ply = call_tool_ok(
        &server,
        "mesh_convert",
        json!({
            "input_path": "out/part.stl",
            "output_path": "out/part.ply",
            "binary": false
        }),
    );
    assert_eq!(conv_ply["output_format"], "ply");

    let conv_3mf = call_tool_ok(
        &server,
        "mesh_convert",
        json!({
            "input_path": "out/part.ply",
            "output_path": "out/part.3mf"
        }),
    );
    assert_eq!(conv_3mf["output_format"], "3mf");

    let grouped_obj = ws.path().join("grouped.obj");
    fs::write(
        &grouped_obj,
        "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 0 0 10\ng base\nf 1 3 2\ng side\nf 1 2 4\nf 2 3 4\nf 3 1 4\n",
    )
    .expect("write grouped obj");
    let obj_copy = call_tool_ok(
        &server,
        "mesh_convert",
        json!({
            "input_path": "grouped.obj",
            "output_path": "grouped_copy.obj"
        }),
    );
    assert_eq!(obj_copy["face_groups_preserved"], 2);
    let obj_inspected = call_tool_ok(
        &server,
        "mesh_inspect",
        json!({ "path": "grouped_copy.obj" }),
    );
    assert_eq!(obj_inspected["face_groups"], json!(["base", "side"]));

    // 5. mesh_repair on mesh with duplicate vertices & degenerate face.
    let broken_obj = ws.path().join("broken.obj");
    fs::write(
        &broken_obj,
        "v 0 0 0\nv 10 0 0\nv 0 10 0\nv 0 0 10\nv 0 0 0\n\
         f 1 3 2\nf 5 2 4\nf 2 3 4\nf 3 1 4\nf 1 1 2\n",
    )
    .expect("write broken obj");
    let repaired = call_tool_ok(
        &server,
        "mesh_repair",
        json!({
            "input_path": "broken.obj",
            "output_path": "repaired.stl",
            "preset": "printing",
            "fill_holes": true,
            "fix_winding": true,
            "keep_largest_component": true
        }),
    );
    assert!(
        repaired["summary"]["vertices_welded"]
            .as_u64()
            .expect("welded")
            >= 1
    );
    assert!(
        repaired["summary"]["degenerates_removed"]
            .as_u64()
            .expect("degen")
            >= 1
    );
    assert_eq!(repaired["after"]["is_watertight"], true);

    // 6. mesh_printability (FDM + orientation suggestion).
    let printable = call_tool_ok(
        &server,
        "mesh_printability",
        json!({
            "path": "out/part.stl",
            "technology": "fdm",
            "min_wall_thickness": 0.8,
            "max_overhang_angle": 45.0,
            "build_volume": [220.0, 220.0, 250.0],
            "suggest_orientation": true,
            "orientation_samples": 12
        }),
    );
    assert_eq!(printable["technology"], "FDM");
    assert!(printable["recommended_orientation"].is_object());

    // 7. mesh_shell (fast method on an open patch).
    let patch_obj = ws.path().join("patch.obj");
    fs::write(
        &patch_obj,
        "v 0 0 0\nv 20 0 0\nv 20 20 0\nv 0 20 0\nf 1 2 3\nf 1 3 4\n",
    )
    .expect("write patch");
    let shelled = call_tool_ok(
        &server,
        "mesh_shell",
        json!({
            "input_path": "patch.obj",
            "output_path": "out/shell.stl",
            "wall_thickness": 2.0,
            "method": "fast"
        }),
    );
    assert!(shelled["face_count"].as_u64().expect("shell faces") > 4);
    assert!(ws.path().join("out/shell.stl").is_file());
}

#[test]
fn sim_inspect_rollout_and_soft_tet_exchange() {
    let ws = TempWorkspace::new("sim_soft");
    let server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("config"));

    let pendulum_xml = r#"
<mujoco model="pendulum">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <body name="bob" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="sphere" size="0.1" mass="1.0"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="torque" joint="hinge" gear="1"/>
  </actuator>
</mujoco>"#;

    // 1. sim_inspect_model (inline MJCF)
    let inspected = call_tool_ok(&server, "sim_inspect_model", json!({ "xml": pendulum_xml }));
    assert_eq!(inspected["dimensions"]["nbody"], 2);
    assert_eq!(inspected["dimensions"]["njnt"], 1);
    assert_eq!(inspected["dimensions"]["nu"], 1);
    assert_eq!(inspected["joints"], json!(["hinge"]));
    assert_eq!(inspected["actuators"], json!(["torque"]));

    // 2. sim_step_rollout (checked forward rollout with trajectory samples)
    let rollout = call_tool_ok(
        &server,
        "sim_step_rollout",
        json!({
            "xml": pendulum_xml,
            "n_steps": 50,
            "qpos": [0.5],
            "qvel": [0.0],
            "ctrl": [0.2],
            "sample_every": 10
        }),
    );
    assert_eq!(rollout["steps_completed"], 50);
    assert_eq!(rollout["samples"].as_array().expect("samples").len(), 5);
    assert!((rollout["time"].as_f64().expect("time") - 0.1).abs() < 1e-12);

    // Reject oversized step budget and bad qpos length.
    let err_steps = call_tool_err(
        &server,
        "sim_step_rollout",
        json!({ "xml": pendulum_xml, "n_steps": 500_000 }),
    );
    assert!(err_steps.contains("exceeds maximum"));
    let err_qpos = call_tool_err(
        &server,
        "sim_step_rollout",
        json!({ "xml": pendulum_xml, "n_steps": 1, "qpos": [0.1, 0.2] }),
    );
    assert!(err_qpos.contains("does not match"));

    // 3. soft_tet_mesh_inspect (volumetric TetMesh + FieldResult + boundary export)
    let soft = call_tool_ok(
        &server,
        "soft_tet_mesh_inspect",
        json!({
            "tet_mesh": {
                "vertices": [
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0]
                ],
                "tets": [[0, 1, 2, 3]],
                "cell_groups": { "core": [0] },
                "boundary_groups": { "base": [[0, 2, 1]] }
            },
            "fields": {
                "von_mises": { "location": "cell", "unit": "Pa", "scalars": [1250.0] },
                "disp": {
                    "location": "vertex",
                    "unit": "m",
                    "vectors": [
                        [0.0, 0.0, 0.0],
                        [0.01, 0.0, 0.0],
                        [0.0, 0.01, 0.0],
                        [0.0, 0.0, -0.02]
                    ]
                }
            },
            "boundary_output_path": "soft/boundary.ply"
        }),
    );
    assert_eq!(soft["vertex_count"], 4);
    assert_eq!(soft["tet_count"], 1);
    assert_eq!(soft["boundary_face_count"], 4);
    assert_eq!(soft["cell_groups"], json!(["core"]));
    assert_eq!(soft["boundary_groups"], json!(["base"]));
    let channels = soft["projected_surface"]["channels"]
        .as_array()
        .expect("channels");
    assert!(channels.iter().any(|c| c == "von_mises"));
    assert!(channels.iter().any(|c| c == "disp_mag"));
    assert!(ws.path().join("soft/boundary.ply").is_file());
}

#[test]
fn custom_downstream_tool_registration_and_cli_binary_stdio() {
    struct CustomEchoTool;
    impl McpTool for CustomEchoTool {
        fn name(&self) -> &'static str {
            "custom_echo"
        }
        fn description(&self) -> &'static str {
            "Test custom tool registered by a downstream consumer."
        }
        fn input_schema(&self) -> Value {
            json!({
                "type": "object",
                "properties": { "msg": { "type": "string" } }
            })
        }
        fn call(&self, _ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
            Ok(json!({ "echo": args["msg"] }))
        }
    }

    let ws = TempWorkspace::new("cli_custom");
    let mut server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("config"));
    server.register_tool(Box::new(CustomEchoTool));
    assert_eq!(server.tool_names().len(), 11);

    let echoed = call_tool_ok(&server, "custom_echo", json!({ "msg": "hello" }));
    assert_eq!(echoed["echo"], "hello");

    // End-to-end real binary over OS stdin/stdout pipes.
    let bin = env!("CARGO_BIN_EXE_cf-mcp");
    let help = Command::new(bin)
        .arg("--help")
        .output()
        .expect("run --help");
    assert!(help.status.success());
    let ver = Command::new(bin)
        .arg("--version")
        .output()
        .expect("run --version");
    assert!(ver.status.success());
    let bad = Command::new(bin)
        .arg("--unknown-flag")
        .output()
        .expect("run bad flag");
    assert_eq!(bad.status.code(), Some(2));

    let mut child = Command::new(bin)
        .arg("--root")
        .arg(ws.path())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn cf-mcp");

    {
        let stdin = child.stdin.as_mut().expect("stdin");
        writeln!(
            stdin,
            "{}",
            json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": { "protocolVersion": LATEST_PROTOCOL_VERSION }
            })
        )
        .expect("write init");
        writeln!(
            stdin,
            "{}",
            json!({ "jsonrpc": "2.0", "method": "notifications/initialized" })
        )
        .expect("write initialized");
        writeln!(
            stdin,
            "{}",
            json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/call",
                "params": { "name": "sdk_info", "arguments": {} }
            })
        )
        .expect("write sdk_info");
    }

    let output = child.wait_with_output().expect("wait cf-mcp");
    assert!(
        output.status.success(),
        "cf-mcp exited {:?}, stderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let lines: Vec<&str> = stdout.lines().collect();
    assert_eq!(
        lines.len(),
        2,
        "expected 2 responses (init + sdk_info), got:\n{stdout}"
    );
    let r1: Value = serde_json::from_str(lines[0]).expect("r1 json");
    assert_eq!(r1["result"]["serverInfo"]["name"], "cf-mcp");
    let r2: Value = serde_json::from_str(lines[1]).expect("r2 json");
    assert_eq!(r2["result"]["isError"], false);
    assert_eq!(r2["result"]["structuredContent"]["bevy_free"], true);
}

#[test]
fn protocol_server_and_cli_edge_cases() {
    let ws = TempWorkspace::new("proto_edges");
    let cfg = ServerConfig::new(ws.path())
        .expect("config")
        .with_max_line_bytes(1024);
    let empty_server = McpServer::empty(cfg.clone());
    assert!(empty_server.tool_names().is_empty());
    assert_eq!(empty_server.config().max_line_bytes, 1024);
    assert!(format!("{empty_server:?}").contains("McpServer"));

    let server = McpServer::with_builtin_tools(cfg);

    // Unsigned 64-bit ID (> i64::MAX), float ID, missing/empty method, bad params.
    let big_uint = server
        .handle_json_line(r#"{"jsonrpc":"2.0","id":18446744073709551615,"method":"ping"}"#)
        .expect("uint id");
    assert!(big_uint.error.is_none());

    let float_id = server
        .handle_json_line(r#"{"jsonrpc":"2.0","id":1.5,"method":"ping"}"#)
        .expect("float id");
    assert_eq!(float_id.error.expect("err").code, ERR_INVALID_REQUEST);

    let empty_method = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": 1, "method": "" }))
        .expect("empty method");
    assert_eq!(empty_method.error.expect("err").code, ERR_INVALID_REQUEST);

    let bad_params = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": 1, "method": "ping", "params": 42 }))
        .expect("bad params");
    assert_eq!(bad_params.error.expect("err").code, ERR_INVALID_REQUEST);

    // JsonRpcResponse implements DeserializeOwned (Cow<'static, str>).
    let serialized_resp = serde_json::to_string(&big_uint).expect("serialize");
    let roundtrip_resp: JsonRpcResponse =
        serde_json::from_str(&serialized_resp).expect("deserialize owned");
    assert_eq!(roundtrip_resp.jsonrpc, "2.0");

    // initialize edge cases: omitted params, null protocolVersion, bad protocolVersion, non-object params.
    let init_no_params = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize" }))
        .expect("init no params");
    assert_eq!(
        init_no_params.result.expect("res")["protocolVersion"],
        LATEST_PROTOCOL_VERSION
    );
    let init_bad_pv = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "initialize",
            "params": { "protocolVersion": 123 }
        }))
        .expect("bad pv");
    assert_eq!(init_bad_pv.error.expect("err").code, ERR_INVALID_PARAMS);
    let init_arr = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 3,
            "method": "initialize",
            "params": []
        }))
        .expect("arr params");
    assert_eq!(init_arr.error.expect("err").code, ERR_INVALID_PARAMS);

    // tools/call edge cases: non-object params, empty name, omitted arguments (defaults to {}).
    let tc_non_obj = server
        .handle_value(json!({ "jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": [] }))
        .expect("non-obj");
    assert_eq!(tc_non_obj.error.expect("err").code, ERR_INVALID_PARAMS);
    let tc_empty_name = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 5,
            "method": "tools/call",
            "params": { "name": "" }
        }))
        .expect("empty name");
    assert_eq!(tc_empty_name.error.expect("err").code, ERR_INVALID_PARAMS);
    let tc_omitted_args = server
        .handle_value(json!({
            "jsonrpc": "2.0",
            "id": 6,
            "method": "tools/call",
            "params": { "name": "sdk_info" }
        }))
        .expect("omitted args");
    assert_eq!(tc_omitted_args.result.expect("res")["isError"], false);

    // serve_io: invalid UTF-8 line, overlong line at EOF without trailing newline, valid line without newline.
    let mut raw_stream: Vec<u8> = Vec::new();
    raw_stream.extend_from_slice(&[0xff, 0xfe, b'\n']);
    raw_stream.extend_from_slice(br#"{"jsonrpc":"2.0","id":10,"method":"ping"}"#);
    let mut out = Vec::new();
    server
        .serve_io(Cursor::new(raw_stream), &mut out)
        .expect("serve_io utf8+eof");
    let lines: Vec<String> = String::from_utf8(out)
        .expect("utf8")
        .lines()
        .map(str::to_owned)
        .collect();
    assert_eq!(lines.len(), 2);
    assert_eq!(
        serde_json::from_str::<Value>(&lines[0]).expect("j0")["error"]["code"],
        ERR_PARSE
    );
    assert_eq!(
        serde_json::from_str::<Value>(&lines[1]).expect("j1")["id"],
        10
    );

    let overlong_eof = vec![b'x'; 2048];
    let mut out2 = Vec::new();
    server
        .serve_io(Cursor::new(overlong_eof), &mut out2)
        .expect("serve_io overlong eof");
    let resp: Value =
        serde_json::from_str(String::from_utf8(out2).expect("utf8").trim()).expect("json");
    assert_eq!(resp["error"]["code"], ERR_INVALID_REQUEST);

    // CLI argument parsing coverage.
    assert!(cli_usage().contains("--root"));
    assert!(matches!(
        parse_cli_args(["cf-mcp".to_owned(), "--help".to_owned()]),
        Ok(CliAction::Help)
    ));
    assert!(matches!(
        parse_cli_args(["cf-mcp".to_owned(), "-V".to_owned()]),
        Ok(CliAction::Version)
    ));
    let cli_action = parse_cli_args([
        "cf-mcp".to_owned(),
        "--root".to_owned(),
        ws.path().display().to_string(),
        "--max-line-bytes".to_owned(),
        "4096".to_owned(),
    ])
    .expect("serve args");
    assert!(
        matches!(&cli_action, CliAction::Serve(c) if c.max_line_bytes == 4096),
        "expected Serve(4096), got {cli_action:?}"
    );
    assert!(matches!(
        parse_cli_args(["cf-mcp".to_owned()]),
        Ok(CliAction::Serve(_))
    ));
    assert!(parse_cli_args(["cf-mcp".to_owned(), "--root".to_owned()]).is_err());
    assert!(parse_cli_args(["cf-mcp".to_owned(), "--max-line-bytes".to_owned()]).is_err());
    assert!(
        parse_cli_args([
            "cf-mcp".to_owned(),
            "--max-line-bytes".to_owned(),
            "notanint".to_owned(),
        ])
        .is_err()
    );
    assert!(parse_cli_args(["cf-mcp".to_owned(), "--bogus".to_owned()]).is_err());
}

#[test]
fn sandbox_edge_cases_and_xml_include_isolation() {
    let ws = TempWorkspace::new("sandbox_edges");
    let outside = TempWorkspace::new("sandbox_edges_out");
    let regular_file = ws.path().join("plain.txt");
    fs::write(&regular_file, "hello").expect("write");

    // WorkspaceRoot::new rejects missing path and regular file.
    assert!(matches!(
        WorkspaceRoot::new(ws.path().join("missing_root")),
        Err(SandboxError::InvalidRoot { .. })
    ));
    assert!(matches!(
        WorkspaceRoot::new(&regular_file),
        Err(SandboxError::InvalidRoot { .. })
    ));

    let root = WorkspaceRoot::new(ws.path()).expect("root");
    // Empty/whitespace paths rejected.
    assert!(matches!(
        root.resolve_read("   "),
        Err(SandboxError::InvalidPath { .. })
    ));
    // Directory is not a readable regular file.
    let sub_dir = ws.path().join("subdir");
    fs::create_dir(&sub_dir).expect("mkdir");
    assert!(matches!(
        root.resolve_read("subdir"),
        Err(SandboxError::NotReadableFile { .. })
    ));
    // resolve_write rejects existing directory, `.` / `..`, and regular-file parent.
    assert!(matches!(
        root.resolve_write("subdir"),
        Err(SandboxError::InvalidPath { .. })
    ));
    assert!(matches!(
        root.resolve_write("."),
        Err(SandboxError::InvalidPath { .. })
    ));
    assert!(matches!(
        root.resolve_write("plain.txt/child.stl"),
        Err(SandboxError::InvalidPath { .. })
    ));
    // resolve_write creates nested subdirectories inside root.
    let nested = root.resolve_write("a/b/c/model.stl").expect("nested");
    assert!(nested.starts_with(root.path()));
    assert!(nested.parent().expect("parent").is_dir());

    // Invalid UTF-8 rejected by read_to_string_limited.
    fs::write(ws.path().join("bad.bin"), [0xff, 0xfe, 0xfd]).expect("write bin");
    assert!(matches!(
        root.read_to_string_limited("bad.bin", 1024),
        Err(SandboxError::InvalidPath { .. })
    ));

    #[cfg(unix)]
    {
        // Dangling symlink parent rejected cleanly (never passed to create_dir_all).
        let dangling = ws.path().join("dangling_parent");
        std::os::unix::fs::symlink(outside.path().join("does_not_exist"), &dangling)
            .expect("dangling symlink");
        assert!(matches!(
            root.resolve_write("dangling_parent/sub/out.stl"),
            Err(SandboxError::SymlinkWriteRejected { .. })
        ));

        // Live symlink parent escaping root rejected cleanly.
        let out_dir_link = ws.path().join("escape_dir");
        std::os::unix::fs::symlink(outside.path(), &out_dir_link).expect("dir symlink");
        assert!(matches!(
            root.resolve_write("escape_dir/sub/out.stl"),
            Err(SandboxError::OutsideRoot { .. })
        ));
    }

    // Security check: `cortenforge-mj-compile` falls back to `std::fs::read` when
    // `vfs = None`, so `sim.rs`'s XML safety scanner is the explicit sandbox boundary
    // blocking `<include>`, `<model>`, DTDs, and external `file*`/`*dir` attributes.
    let secret_inc = outside.path().join("secret_body.xml");
    fs::write(
        &secret_inc,
        r#"<mujoco><worldbody><body name="leaked"><geom type="sphere" size="0.1"/></body></worldbody></mujoco>"#,
    )
    .expect("write secret include");
    let server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("cfg"));
    let include_xml = format!(
        r#"<mujoco><include file="{}"/><worldbody/></mujoco>"#,
        secret_inc.display()
    );
    let err_inc = call_tool_err(&server, "sim_inspect_model", json!({ "xml": include_xml }));
    assert!(
        err_inc.contains("disabled in sandboxed MCP mode"),
        "MJCF include must not load external host files; got: {err_inc}"
    );
    let err_mesh = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><asset><mesh name="m" file="/etc/passwd"/></asset><worldbody/></mujoco>"# }),
    );
    assert!(err_mesh.contains("disabled in sandboxed MCP mode"));
    let err_urdf_mesh = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({
            "format": "urdf",
            "xml": r#"<robot name="r"><link name="l"><visual><geometry><mesh filename="/etc/passwd"/></geometry></visual></link></robot>"#
        }),
    );
    assert!(err_urdf_mesh.contains("disabled in sandboxed MCP mode"));
    let err_meshdir = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><compiler meshdir="/etc"/><worldbody/></mujoco>"# }),
    );
    assert!(err_meshdir.contains("disabled in sandboxed MCP mode"));
    let err_dtd = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<!DOCTYPE m [<!ENTITY x SYSTEM "file:///etc/passwd">]><mujoco><worldbody/></mujoco>"# }),
    );
    assert!(err_dtd.contains("disabled in sandboxed MCP mode"));
    let err_quoted_gt = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><asset><mesh name="a>b" file="/etc/passwd"/></asset><worldbody/></mujoco>"# }),
    );
    assert!(err_quoted_gt.contains("disabled in sandboxed MCP mode"));

    // Comments and XML processing instructions remain permitted.
    let ok_comment = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": r#"<?xml version="1.0"?><mujoco><!-- <include file="/etc/passwd"/> --><worldbody><body name="my_file_body"><geom type="sphere" size="0.1"/></body></worldbody></mujoco>"#
        }),
    );
    assert_eq!(ok_comment["dimensions"]["nbody"], 2);
}

#[test]
fn all_design_mesh_sim_and_soft_ops_and_validation_errors() {
    let ws = TempWorkspace::new("all_ops");
    let server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("cfg"));

    // 1. Remaining CSG/SDF ops: ellipsoid, torus, cone, union, intersect, smooth_subtract,
    // smooth_intersect, shell, offset, infill (gyroid & schwarz_p).
    let combo = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "union",
                "a": {
                    "op": "smooth_intersect",
                    "a": {
                        "op": "offset",
                        "distance": 0.2,
                        "child": { "op": "ellipsoid", "radii": [5.0, 4.0, 3.0] }
                    },
                    "b": { "op": "torus", "major": 4.0, "minor": 2.0 },
                    "k": 0.5
                },
                "b": {
                    "op": "smooth_subtract",
                    "a": {
                        "op": "shell",
                        "thickness": 1.0,
                        "child": { "op": "cone", "radius": 4.0, "height": 6.0 }
                    },
                    "b": {
                        "op": "intersect",
                        "a": { "op": "sphere", "radius": 3.0 },
                        "b": { "op": "cuboid", "half_extents": [2.5, 2.5, 2.5] }
                    },
                    "k": 0.3
                }
            },
            "tolerance": 1.5
        }),
    );
    assert!(combo["face_count"].as_u64().expect("faces") > 10);

    for kind in ["gyroid", "schwarz_p"] {
        let inf = call_tool_ok(
            &server,
            "design_solid_to_mesh",
            json!({
                "solid": {
                    "op": "infill",
                    "kind": kind,
                    "scale": 0.6,
                    "lattice_thickness": 0.8,
                    "wall_thickness": 1.0,
                    "child": { "op": "cuboid", "half_extents": [6.0, 6.0, 6.0] }
                },
                "tolerance": 2.0
            }),
        );
        assert!(inf["face_count"].as_u64().expect("infill faces") > 10);
    }

    // Design validation errors: bad mesher, bad infill kind, nested infill, unknown field,
    // non-positive radius, depth limit, node count limit.
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({ "solid": { "op": "sphere", "radius": 3.0 }, "tolerance": 1.0, "mesher": "bogus" })
        )
        .contains("mesher")
    );
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({
                "solid": {
                    "op": "infill",
                    "kind": "voronoi",
                    "scale": 1.0,
                    "lattice_thickness": 0.5,
                    "wall_thickness": 1.0,
                    "child": { "op": "sphere", "radius": 3.0 }
                },
                "tolerance": 1.0
            })
        )
        .contains("infill.kind")
    );
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({
                "solid": {
                    "op": "infill",
                    "kind": "gyroid",
                    "scale": 1.0,
                    "lattice_thickness": 0.5,
                    "wall_thickness": 1.0,
                    "child": {
                        "op": "infill",
                        "kind": "gyroid",
                        "scale": 1.0,
                        "lattice_thickness": 0.5,
                        "wall_thickness": 1.0,
                        "child": { "op": "sphere", "radius": 3.0 }
                    }
                },
                "tolerance": 1.0
            })
        )
        .contains("nested `infill`")
    );
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({ "solid": { "op": "sphere", "radius": 3.0, "extra": 1 }, "tolerance": 1.0 })
        )
        .contains("unknown field")
    );
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({ "solid": { "op": "sphere", "radius": -1.0 }, "tolerance": 1.0 })
        )
        .contains("radius")
    );
    let mut deep = json!({ "op": "sphere", "radius": 2.0 });
    for _ in 0..70 {
        deep = json!({ "op": "offset", "distance": 0.0, "child": deep });
    }
    assert!(
        call_tool_err(
            &server,
            "design_solid_to_mesh",
            json!({ "solid": deep, "tolerance": 1.0 })
        )
        .contains("nesting depth")
    );

    // 2. Mesh inspect weld_stl=false vs true, repair presets/errors, convert formats/errors,
    // printability presets/errors, shell high_quality + offset + budget guards.
    let _ = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": { "op": "cuboid", "half_extents": [5.0, 5.0, 5.0] },
            "tolerance": 2.5,
            "output_path": "cube.stl"
        }),
    );
    let raw_stl = call_tool_ok(
        &server,
        "mesh_inspect",
        json!({ "path": "cube.stl", "include_obb": false, "weld_stl": false }),
    );
    assert_eq!(raw_stl["stl_vertices_deduplicated"], 0);
    assert!(raw_stl["obb"].is_null());
    assert_eq!(raw_stl["report"]["is_watertight"], false);

    let welded_stl = call_tool_ok(
        &server,
        "mesh_inspect",
        json!({ "path": "cube.stl", "weld_stl": true }),
    );
    assert!(
        welded_stl["stl_vertices_deduplicated"]
            .as_u64()
            .expect("dedup")
            > 0
    );
    assert_eq!(welded_stl["report"]["is_watertight"], true);

    for preset in ["default", "scans", "cad"] {
        let _ = call_tool_ok(
            &server,
            "mesh_repair",
            json!({
                "input_path": "cube.stl",
                "output_path": format!("repaired_{preset}.obj"),
                "preset": preset,
                "weld_epsilon": 1e-4
            }),
        );
    }
    assert!(
        call_tool_err(
            &server,
            "mesh_repair",
            json!({ "input_path": "cube.stl", "output_path": "x.stl", "preset": "invalid" })
        )
        .contains("preset")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_repair",
            json!({ "input_path": "cube.stl", "output_path": "x.stl", "weld_epsilon": 0.0 })
        )
        .contains("weld_epsilon")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_repair",
            json!({
                "input_path": "cube.stl",
                "output_path": "x.stl",
                "fill_holes": true,
                "max_hole_edges": 2
            })
        )
        .contains("max_hole_edges")
    );

    let _ = call_tool_ok(
        &server,
        "mesh_convert",
        json!({ "input_path": "cube.stl", "output_path": "cube_out.stl", "binary": false }),
    );
    let _ = call_tool_ok(
        &server,
        "mesh_convert",
        json!({ "input_path": "cube.stl", "output_path": "cube_out.obj" }),
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_convert",
            json!({ "input_path": "cube.stl", "output_path": "cube.xyz" })
        )
        .contains("unsupported mesh extension")
    );

    for tech in ["sla", "sls", "mjf"] {
        let r = call_tool_ok(
            &server,
            "mesh_printability",
            json!({ "path": "cube.stl", "technology": tech }),
        );
        assert!(r["summary"].is_string());
    }
    assert!(
        call_tool_err(
            &server,
            "mesh_printability",
            json!({ "path": "cube.stl", "technology": "laser" })
        )
        .contains("technology")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_printability",
            json!({ "path": "cube.stl", "max_overhang_angle": 95.0 })
        )
        .contains("max_overhang_angle")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_printability",
            json!({ "path": "cube.stl", "suggest_orientation": true, "orientation_samples": 0 })
        )
        .contains("orientation_samples")
    );

    // mesh_shell: high_quality + offset + voxel budget guards + bad args.
    let hq_shell = call_tool_ok(
        &server,
        "mesh_shell",
        json!({
            "input_path": "cube.stl",
            "output_path": "cube_hq_shell.stl",
            "wall_thickness": 2.0,
            "offset": 0.5,
            "voxel_size": 1.5,
            "method": "high_quality"
        }),
    );
    assert_eq!(hq_shell["method"], "high_quality");
    assert!(hq_shell["face_count"].as_u64().expect("faces") > 0);
    assert!(
        call_tool_err(
            &server,
            "mesh_shell",
            json!({
                "input_path": "cube.stl",
                "output_path": "dos.stl",
                "wall_thickness": 2.0,
                "voxel_size": 0.01,
                "method": "high_quality"
            })
        )
        .contains("safety")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_shell",
            json!({
                "input_path": "cube.stl",
                "output_path": "dos_off.stl",
                "wall_thickness": 2.0,
                "offset": 1.0,
                "voxel_size": 0.01,
                "method": "fast"
            })
        )
        .contains("safety")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_shell",
            json!({
                "input_path": "cube.stl",
                "output_path": "bad.stl",
                "wall_thickness": 2.0,
                "method": "turbo"
            })
        )
        .contains("method")
    );

    // 3. sim_inspect_model via file path and URDF, plus error paths.
    let urdf = r#"
<robot name="boxbot">
  <link name="base">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.2 0.2 0.2"/></geometry>
    </collision>
  </link>
</robot>"#;
    fs::write(ws.path().join("bot.urdf"), urdf).expect("write urdf");
    let urdf_info = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({ "path": "bot.urdf", "format": "urdf" }),
    );
    assert!(urdf_info["dimensions"]["nbody"].as_i64().expect("nbody") >= 1);

    assert!(
        call_tool_err(&server, "sim_inspect_model", json!({}))
            .contains("either inline `xml` or workspace `path`")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": "<mujoco/>", "path": "bot.urdf" })
        )
        .contains("not both")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": "<mujoco/>", "format": "sdf" })
        )
        .contains("format")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_step_rollout",
            json!({ "path": "bot.urdf", "format": "urdf", "n_steps": 1, "sample_every": 0 })
        )
        .contains("sample_every")
    );

    // 4. soft_tet_mesh_inspect from JSON file path + error branches.
    let tet_json = json!({
        "vertices": [[0.0,0.0,0.0],[1.0,0.0,0.0],[0.0,1.0,0.0],[0.0,0.0,1.0]],
        "tets": [[0,1,2,3]]
    });
    fs::write(ws.path().join("tet.json"), tet_json.to_string()).expect("write tet");
    let from_file = call_tool_ok(
        &server,
        "soft_tet_mesh_inspect",
        json!({ "path": "tet.json" }),
    );
    assert_eq!(from_file["tet_count"], 1);

    assert!(call_tool_err(&server, "soft_tet_mesh_inspect", json!({})).contains("either inline"));
    assert!(
        call_tool_err(
            &server,
            "soft_tet_mesh_inspect",
            json!({ "tet_mesh": tet_json, "path": "tet.json" })
        )
        .contains("not both")
    );
    assert!(
        call_tool_err(
            &server,
            "soft_tet_mesh_inspect",
            json!({
                "path": "tet.json",
                "fields": { "bad": { "location": "edge", "scalars": [1.0] } }
            })
        )
        .contains("location")
    );
    assert!(
        call_tool_err(
            &server,
            "soft_tet_mesh_inspect",
            json!({
                "path": "tet.json",
                "fields": { "both": { "location": "cell", "scalars": [1.0], "vectors": [[0.0,0.0,0.0]] } }
            })
        )
        .contains("not both")
    );
    assert!(
        call_tool_err(
            &server,
            "soft_tet_mesh_inspect",
            json!({
                "path": "tet.json",
                "fields": { "none": { "location": "cell" } }
            })
        )
        .contains("either `scalars` or `vectors`")
    );

    // 5. sdk_info rejects unexpected arguments.
    assert!(call_tool_err(&server, "sdk_info", json!({ "extra": 1 })).contains("no arguments"));
}

#[test]
fn security_hardening_oom_panics_oracles_and_protocols() {
    let ws = TempWorkspace::new("sec_hardening");
    let cfg = ServerConfig::new(ws.path())
        .expect("cfg")
        .with_max_line_bytes(1024)
        .with_max_file_bytes(4096);
    let server = McpServer::with_builtin_tools(cfg);

    // Binary STL header guard: 84-byte file claiming u32::MAX faces rejected without OOM.
    let mut stl_bomb = vec![0_u8; 84];
    stl_bomb[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
    fs::write(ws.path().join("bomb.stl"), &stl_bomb).expect("write stl bomb");
    let err_stl_bomb = call_tool_err(&server, "mesh_inspect", json!({ "path": "bomb.stl" }));
    assert!(
        err_stl_bomb.contains("exceeding safety limit") || err_stl_bomb.contains("truncated"),
        "expected STL header guard error, got: {err_stl_bomb}"
    );

    // Binary PLY header guard: 70-byte 0-property element claiming 1B entries rejected without OOM.
    let ply_bomb = "ply\nformat binary_little_endian 1.0\nelement vertex 1000000000\nend_header\n";
    fs::write(ws.path().join("bomb.ply"), ply_bomb).expect("write ply bomb");
    let err_ply_bomb = call_tool_err(&server, "mesh_inspect", json!({ "path": "bomb.ply" }));
    assert!(
        err_ply_bomb.contains("zero properties") || err_ply_bomb.contains("safety limit"),
        "expected PLY header guard error, got: {err_ply_bomb}"
    );

    // PLY grammar panic guard: >u64::MAX version and element counts rejected before ply-rs parses.
    fs::write(
        ws.path().join("ver_ovf.ply"),
        "ply\nformat ascii 99999999999999999999.0\nend_header\n",
    )
    .expect("write ver_ovf ply");
    let err_ply_ver = call_tool_err(&server, "mesh_inspect", json!({ "path": "ver_ovf.ply" }));
    assert!(
        err_ply_ver.contains("out of range") || err_ply_ver.contains("PLY"),
        "got: {err_ply_ver}"
    );
    fs::write(
        ws.path().join("cnt_ovf.ply"),
        "ply\nformat ascii 1.0\nelement vertex 99999999999999999999\nend_header\n",
    )
    .expect("write cnt_ovf ply");
    let err_ply_cnt = call_tool_err(&server, "mesh_inspect", json!({ "path": "cnt_ovf.ply" }));
    assert!(
        err_ply_cnt.contains("out of range") || err_ply_cnt.contains("PLY"),
        "got: {err_ply_cnt}"
    );

    // PLY overlong property declaration rejected cleanly before DefaultElement cloning.
    let long_prop_ply = format!(
        "ply\nformat binary_little_endian 1.0\nelement vertex 10\nproperty uchar {}\nend_header\n",
        "a".repeat(400)
    );
    fs::write(ws.path().join("long_prop.ply"), long_prop_ply).expect("write long_prop ply");
    let err_long_prop = call_tool_err(&server, "mesh_inspect", json!({ "path": "long_prop.ply" }));
    assert!(
        err_long_prop.contains("maximum length"),
        "got: {err_long_prop}"
    );

    // OBJ overlong object/group name rejected cleanly.
    let long_obj = format!(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\no {}\nf 1 2 3\n",
        "a".repeat(400)
    );
    fs::write(ws.path().join("long_obj.obj"), long_obj).expect("write long_obj");
    let err_long_obj = call_tool_err(&server, "mesh_inspect", json!({ "path": "long_obj.obj" }));
    assert!(
        err_long_obj.contains("maximum length"),
        "got: {err_long_obj}"
    );

    // OBJ active-group guard: `g` directive exceeding 256 distinct groups rejected cleanly.
    let mut g_line = String::from("g");
    for k in 0..300 {
        write!(g_line, " g{k}").expect("format group");
    }
    let obj_group_bomb = format!("v 0 0 0\nv 1 0 0\nv 0 1 0\n{g_line}\nf 1 2 3\n");
    fs::write(ws.path().join("group_bomb.obj"), obj_group_bomb).expect("write group bomb");
    let err_obj_groups =
        call_tool_err(&server, "mesh_inspect", json!({ "path": "group_bomb.obj" }));
    assert!(
        err_obj_groups.contains("maximum active groups"),
        "expected OBJ active-group guard error, got: {err_obj_groups}"
    );

    // Oversized mesh file rejected by max_file_bytes.
    fs::write(ws.path().join("huge.obj"), "v 0 0 0\n".repeat(1000)).expect("write huge obj");
    let err_huge_mesh = call_tool_err(&server, "mesh_inspect", json!({ "path": "huge.obj" }));
    assert!(err_huge_mesh.contains("exceeds maximum"));

    // Corrupt PLY with out-of-bounds and negative face indices rejected (zero panic).
    let oob_ply = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 999999\n";
    fs::write(ws.path().join("oob.ply"), oob_ply).expect("write oob ply");
    let err_oob = call_tool_err(&server, "mesh_inspect", json!({ "path": "oob.ply" }));
    assert!(err_oob.contains("out-of-bounds"), "got: {err_oob}");

    let neg_ply = "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 -1\n";
    fs::write(ws.path().join("neg.ply"), neg_ply).expect("write neg ply");
    let err_neg = call_tool_err(
        &server,
        "mesh_convert",
        json!({ "input_path": "neg.ply", "output_path": "out.stl" }),
    );
    assert!(err_neg.contains("out-of-bounds"), "got: {err_neg}");

    // Binary STL containing NaN vertex coordinate rejected cleanly.
    let mut nan_stl = vec![0_u8; 84 + 50];
    nan_stl[80..84].copy_from_slice(&1_u32.to_le_bytes());
    nan_stl[84 + 12..84 + 16].copy_from_slice(&f32::NAN.to_le_bytes());
    fs::write(ws.path().join("nan.stl"), &nan_stl).expect("write nan stl");
    let err_nan_stl = call_tool_err(&server, "mesh_inspect", json!({ "path": "nan.stl" }));
    assert!(err_nan_stl.contains("non-finite"), "got: {err_nan_stl}");

    // Subnormal scale.factor rejected cleanly (zero interval_scale_uniform clamp panic).
    let err_subnormal = call_tool_err(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": { "op": "scale", "factor": 1e-310, "child": { "op": "sphere", "radius": 1.0 } },
            "tolerance": 1.0
        }),
    );
    assert!(
        err_subnormal.contains("scale.factor"),
        "got: {err_subnormal}"
    );

    // Extreme translate + rotate inside subtract must never panic in interval rotation/clamp.
    let extreme_sub = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "subtract",
                "a": { "op": "sphere", "radius": 1.0 },
                "b": {
                    "op": "translate",
                    "offset": [1.7e308, 1.7e308, 0.0],
                    "child": {
                        "op": "rotate_xyz",
                        "angles_deg": [0.0, 0.0, 90.0],
                        "child": { "op": "sphere", "radius": 1.0 }
                    }
                }
            },
            "tolerance": 1.0
        }),
    );
    assert!(extreme_sub["vertex_count"].as_u64().is_some());

    // Compact MJCF/URDF OOM bombs + oversized inline XML rejected before compilation.
    let mut repeated_hfields = String::from("<mujoco><asset>");
    for k in 0..10 {
        write!(
            repeated_hfields,
            r#"<hfield name="h{k}" nrow="500" ncol="500" size="1 1 1 1"/>"#
        )
        .expect("format hfield");
    }
    repeated_hfields.push_str("</asset><worldbody/></mujoco>");
    let replicated_geoms = format!(
        r#"<mujoco><worldbody><replicate count="1024">{}</replicate></worldbody></mujoco>"#,
        (0..25)
            .map(|_| r#"<geom type="sphere" size="0.1"/>"#)
            .collect::<String>()
    );
    let replicated_sites = format!(
        r#"<mujoco><size memory="1M" nuser_site="1024"/><worldbody><replicate count="1024"><body>{}</body></replicate></worldbody></mujoco>"#,
        "<site/>".repeat(20)
    );
    let mut trailing_default_2d_tex = String::from("<mujoco><asset>");
    for i in 0..20 {
        write!(
            trailing_default_2d_tex,
            r#"<texture name="t{i}" type="2d" builtin="flat" height="64"/>"#
        )
        .expect("format tex");
    }
    trailing_default_2d_tex
        .push_str(r#"</asset><default><texture type="2d" width="4096" height="1"/></default><worldbody/></mujoco>"#);
    let inline_user_overflow = format!(
        r#"<mujoco><worldbody><body name="u" user="{}"/></worldbody></mujoco>"#,
        "0 ".repeat(1_025).trim()
    );
    let oom_xmls: &[&str] = &[
        r#"<mujoco><size memory="100G"/><worldbody/></mujoco>"#,
        r#"<mujoco><size nstack="500000000"/><worldbody/></mujoco>"#,
        r#"<mujoco><size njmax="100000"/><worldbody/></mujoco>"#,
        r#"<mujoco><size njmax="1200"/><worldbody/></mujoco>"#,
        r#"<mujoco><size nkey="100000000"/><worldbody/></mujoco>"#,
        r#"<mujoco><size nuser_body="1000000000"/><worldbody/></mujoco>"#,
        r#"<mujoco><option iterations="2000000000"/><worldbody/></mujoco>"#,
        r#"<mujoco><compiler><lengthrange mode="all" inttotal="1e9" timestep="1e-6" uselimit="false"/></compiler><worldbody><body><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        r#"<mujoco><compiler><lengthrange mode="all" x:mode="none" inttotal="1e9" timestep="1e-6"/></compiler><worldbody/></mujoco>"#,
        r#"<mujoco><compiler><lengthrange mode="all" inttotal="1e9" timestep="1e-6"/></compiler><lengthrange mode="none"/><worldbody/></mujoco>"#,
        r#"<mujoco><compiler><lengthrange mode="none" inttotal="1e9" timestep="1e-9"/></compiler><compiler><lengthrange mode="all"/></compiler><worldbody><body><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>"#,
        r#"<mujoco><compiler><lengthrange inttotal="2000" timestep="1"/></compiler><compiler><lengthrange timestep="0.005"/></compiler><worldbody/></mujoco>"#,
        r#"<mujoco><default><joint type="free"/></default><worldbody><replicate count="350"><body><joint x:type="fixed"/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><asset><texture name="t0" builtin="flat" width="4096" height="1" x:type="2d"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><size x:memory="1K" njmax="1000"/><worldbody><replicate count="500"><body><joint type="hinge"/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><default><size memory="1K"/></default><size njmax="1000"/><worldbody><replicate count="500"><body><joint type="hinge"/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" dim="3" x:dim="1" count="2 1000 1000"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="boom" type="circle" dim="3" count="2 1000 1000"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="boom" type="circle" count="2 500000 1"/></worldbody></mujoco>"#,
        r#"<mujoco><default><mesh builtin="plate" params="128 128"/></default><asset><mesh name="m0"/><mesh name="m1"/><mesh name="m2"/><mesh name="m3"/><mesh name="m4"/><mesh name="m5"/><mesh name="m6"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><size memory="1M"/><worldbody><body name="anchor"><flexcomp name="f" type="grid" count="8 8 10" dim="3" rigid="true"/></body><replicate count="1024"><body name="anchor"/></replicate></worldbody></mujoco>"#,
        r#"<mujoco><default><pid nsample="16777216"/></default><worldbody><body><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><pid joint="j" kp="1"/></actuator></mujoco>"#,
        r#"<mujoco><default><orientation nsample="16777216"/></default><worldbody/></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="10"><body name="b0"><site name="s0"/><geom type="sphere" size="0.1"/></body></replicate><replicate count="10"><body name="b1"><site name="s1"/><geom type="sphere" size="0.1"/></body></replicate><replicate count="10"><body name="b2"><site name="s2"/><geom type="sphere" size="0.1"/></body></replicate><replicate count="10"><body name="b3"><site name="s3"/><geom type="sphere" size="0.1"/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="1000"><body name="b0"><geom type="sphere" size="0.1"/></body></replicate><replicate count="1000"><body name="b1"><geom type="sphere" size="0.1"/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><asset><mesh name="m" builtin="plate" params="128 128"/></asset><worldbody><body><geom type="sdf" mesh="m"/></body></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="1000"><body name="b0"><geom type="sphere" size="0.1"/></body></replicate></worldbody><deformable><flex name="f" dim="3" body="b0" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3 0 1 2 3"/></deformable></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="1000"><body name="b0"><geom type="sphere" size="0.1"/></body></replicate></worldbody><contact><exclude body1="b0" body2="b0"/><exclude body1="b0" body2="b0"/><exclude body1="b0" body2="b0"/><exclude body1="b0" body2="b0"/><exclude body1="b0" body2="b0"/><exclude body1="b0" body2="b0"/></contact></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="1000"><body name="b0"><geom type="sphere" size="0.1"/></body></replicate></worldbody><custom><tuple name="t1"/><tuple name="t2"/><tuple name="t3"/></custom></mujoco>"#,
        r#"<mujoco><sensor><user dim="500000000"/></sensor><worldbody/></mujoco>"#,
        r#"<mujoco><sensor><contact num="500000000" data="force"/></sensor><worldbody/></mujoco>"#,
        r#"<mujoco><size memory="1M" nuser_sensor="1024"/><worldbody><replicate count="1024"><body name="b"><geom name="g" type="sphere" size="0.1"/></body></replicate></worldbody><sensor><contact geom1="g" data="found"/><contact geom1="g" data="found"/><contact geom1="g" data="found"/></sensor></mujoco>"#,
        r#"<mujoco><worldbody><camera name="c" resolution="50000 50000"/></worldbody><sensor><rangefinder camera="c" data="dist"/></sensor></mujoco>"#,
        r#"<mujoco><worldbody><camera name="c" resolution="200 200"/></worldbody><sensor><rangefinder camera="c" data="dist"/></sensor></mujoco>"#,
        r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><general joint="j" dyntype="user" actdim="500000000"/></actuator></mujoco>"#,
        r#"<mujoco><worldbody><body><geom type="sphere" size="0.1"/></body></worldbody><sensor><clock nsample="16777216"/></sensor></mujoco>"#,
        r#"<mujoco><asset><mesh name="m" builtin="plate" params="128 128"/></asset><worldbody><body name="b"><geom name="g" type="mesh" mesh="m"/></body></worldbody><sensor><tactile geom="g" mesh="m"/><tactile geom="g" mesh="m"/></sensor></mujoco>"#,
        r#"<mujoco><asset><hfield name="h" nrow="46340" ncol="46340" size="1 1 1 1"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t" type="2d" builtin="flat" width="26000" height="26000"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t0" type="cube" builtin="flat" width="4096"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><default><texture width="4000"/></default><asset><texture name="t" type="2d" builtin="flat" height="4000"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t1" builtin="flat" height="1"/><texture name="t2" builtin="flat" height="1"/></asset><default><texture width="800"/></default><worldbody/></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="100"><replicate count="100"><body name="b"><geom type="sphere" size="0.1"/></body></replicate></replicate></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="400"><body><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><joint/><joint/><joint/></body></replicate></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" count="500 500 500" spacing=".1 .1 .1"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" dim="3" count="7 7 7" spacing="1 1 1"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" dim="3" count="3 3 3" spacing="1 1 1" dof="quadratic" cellcount="5 5 5"/></worldbody></mujoco>"#,
        r#"<mujoco><size njmax="1"/><worldbody><replicate count="40"><flexcomp name="f" type="direct" dim="3" dof="quadratic" point="0 0 0 1 0 0 0 1 0 0 0 1" element="0 1 2 3"/></replicate></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" type="grid" count="2 2 2" dof="trilinear" cellcount="500 500 500"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" dim="3"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="10"><flexcomp name="f"/></replicate></worldbody></mujoco>"#,
        r#"<mujoco><asset><mesh name="m1" builtin="supersphere" params="64 1 1"/></asset><worldbody><flexcomp type="mesh" name="f" mesh="m1" dim="2"/></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><replicate count="350"><body><joint/></body></replicate></worldbody><default><joint type="free"/></default></mujoco>"#,
        r#"<mujoco><deformable><flex name="f" cellcount="10 10 10" dof="quadratic" body="world" element="0 1 2"/></deformable><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t" type="2d" builtin="flat" width="32" height="32" nchannel="99"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><mesh name="m0" builtin="supersphere" params="2800 1 1"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><default><mesh params="2800 1 1"/></default><asset><mesh name="m0" builtin="supersphere"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><custom><numeric name="n0" size="10000000"/></custom><worldbody/></mujoco>"#,
        &repeated_hfields,
        &replicated_sites,
        &trailing_default_2d_tex,
        &inline_user_overflow,
    ];
    for bomb in oom_xmls {
        let err = call_tool_err(&server, "sim_inspect_model", json!({ "xml": bomb }));
        assert!(
            err.contains("safety limit"),
            "expected OOM safety guard for `{bomb}`, got: {err}"
        );
    }
    let err_attach = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><worldbody><body name="b0"><geom type="sphere" size="0.1"/></body><body name="b1"><attach body="b0" prefix="a"/></body></worldbody></mujoco>"# }),
    );
    assert!(
        err_attach.contains("disabled in sandboxed MCP mode"),
        "got: {err_attach}"
    );
    let err_entity_builtin = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><asset><mesh name="m" builtin="&#x73;upersphere" params="256 1 1"/></asset><worldbody/></mujoco>"# }),
    );
    assert!(
        err_entity_builtin.contains("character entities"),
        "got: {err_entity_builtin}"
    );
    let err_entity_point = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><worldbody><flexcomp name="f" type="direct" dim="1" point="0&#x20;0&#x20;0&#x20;1&#x20;0&#x20;0"/></worldbody></mujoco>"# }),
    );
    assert!(
        err_entity_point.contains("character entities"),
        "got: {err_entity_point}"
    );

    // Larger XML safety regressions (flex element count & URDF mimic equalities) on default limit server.
    let big_server = McpServer::with_builtin_tools(ServerConfig::new(ws.path()).expect("big cfg"));
    let huge_flex_elems = format!(
        r#"<mujoco><deformable><flex name="f" dim="3" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="{}"/></deformable><worldbody/></mujoco>"#,
        "0 1 2 3 ".repeat(4_500).trim()
    );
    let err_flex_elems = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": huge_flex_elems }),
    );
    assert!(
        err_flex_elems.contains("safety limit"),
        "got: {err_flex_elems}"
    );
    let key_plastic_bomb = format!(
        r#"<mujoco><size nkey="1000" memory="1M"/><deformable><flex name="f" dim="3" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="{}"><elasticity young="1e5" yield="1"/></flex></deformable><worldbody/></mujoco>"#,
        "0 1 2 3 ".repeat(3_000).trim()
    );
    let err_key_plastic = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": key_plastic_bomb }),
    );
    assert!(
        err_key_plastic.contains("safety limit"),
        "got: {err_key_plastic}"
    );
    let mesh_flex_face_bomb = format!(
        r#"<mujoco><asset><mesh name="m" vertex="1 0 0 0 1 0 0 0 1 -1 -1 -1" face="{}"/></asset><worldbody><flexcomp name="f" type="mesh" mesh="m" dim="3" origin="0 0 0"/></worldbody></mujoco>"#,
        "0 1 2 ".repeat(10_000).trim()
    );
    let err_mesh_flex_faces = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": mesh_flex_face_bomb }),
    );
    assert!(
        err_mesh_flex_faces.contains("safety limit"),
        "got: {err_mesh_flex_faces}"
    );
    let mut mimic_urdf =
        String::from(r#"<robot name="m"><mujoco><size njmax="1"/></mujoco><link name="l0"/>"#);
    for k in 1..=1_250 {
        write!(
            mimic_urdf,
            r#"<link name="l{k}"/><joint name="j{k}" type="revolute"><parent link="l0"/><child link="l{k}"/><mimic joint="j1"/></joint>"#
        )
        .expect("format mimic");
    }
    mimic_urdf.push_str("</robot>");
    let err_mimic = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": mimic_urdf, "format": "urdf" }),
    );
    assert!(err_mimic.contains("safety limit"), "got: {err_mimic}");

    // Default `<muscle/>` propagates lengthrange targeting across all `<general>` actuators.
    let mut default_muscle_lr = String::from(
        r#"<mujoco><default><muscle/></default><worldbody><body><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator>"#,
    );
    for _ in 0..30 {
        default_muscle_lr.push_str(r#"<general joint="j"/>"#);
    }
    default_muscle_lr.push_str("</actuator></mujoco>");
    let err_default_muscle = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": default_muscle_lr }),
    );
    assert!(
        err_default_muscle.contains("safety limit"),
        "got: {err_default_muscle}"
    );

    // Inline `<numeric data="..."/>` (omitted `size`) and URDF `<collision>` geom caps.
    let huge_num_data = format!(
        r#"<mujoco><custom><numeric name="n" data="{}"/></custom><worldbody/></mujoco>"#,
        "0 ".repeat(10_005).trim()
    );
    let err_num_data = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": huge_num_data }),
    );
    assert!(err_num_data.contains("safety limit"), "got: {err_num_data}");

    let mut huge_urdf_cols = String::from(r#"<robot name="c"><link name="l0">"#);
    for _ in 0..20_005 {
        huge_urdf_cols
            .push_str(r#"<collision><geometry><sphere radius="0.1"/></geometry></collision>"#);
    }
    huge_urdf_cols.push_str("</link></robot>");
    let err_urdf_cols = call_tool_err(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": huge_urdf_cols, "format": "urdf" }),
    );
    assert!(
        err_urdf_cols.contains("safety limit"),
        "got: {err_urdf_cols}"
    );

    // Engine panics (e.g. IPC without discrete integrator, RK4 + invdiscrete) must return
    // structured tool errors without crashing the MCP server.
    let err_ipc_panic = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<mujoco><option><flag ipc="enable"/></option><worldbody/></mujoco>"# }),
    );
    assert!(
        err_ipc_panic.contains("discrete") || err_ipc_panic.contains("failed"),
        "got: {err_ipc_panic}"
    );
    let err_rk4_inv_panic = call_tool_err(
        &server,
        "sim_step_rollout",
        json!({
            "xml": r#"<mujoco><option integrator="RK4"><flag fwdinv="enable" invdiscrete="enable"/></option><worldbody><body name="b"><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><equality><joint joint1="j"/></equality></mujoco>"#,
            "n_steps": 1
        }),
    );
    assert!(
        err_rk4_inv_panic.contains("RK4") || err_rk4_inv_panic.contains("failed"),
        "got: {err_rk4_inv_panic}"
    );
    // Server remains healthy after caught engine panics.
    let after_panic = call_tool_ok(&server, "sdk_info", json!({}));
    assert_eq!(after_panic["headless"], true);

    // Sparse Jacobian (`nJmom` / `nJfe` / `nM`) and `key_ctrl` / `springyield` plasticity budgets.
    let so3_njmom_bomb = format!(
        r#"<mujoco><size memory="1M"/><worldbody><replicate count="333"><body name="b"><freejoint/><geom type="sphere" size="0.1"/><site name="s0"/><site name="s1"/></body></replicate></worldbody><actuator>{}</actuator></mujoco>"#,
        r#"<general gaintype="so3" biastype="so3" dyntype="none" gainprm="0" site="s0" refsite="s1"/>"#
            .repeat(6)
    );
    let err_so3_njmom = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": so3_njmom_bomb }),
    );
    assert!(
        err_so3_njmom.contains("safety limit"),
        "got: {err_so3_njmom}"
    );

    let key_ctrl_plastic_bomb = format!(
        r#"<mujoco><size nkey="1000" memory="1M"/><worldbody><replicate count="1000"><body name="b"><joint name="h" type="hinge" springyield="1"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><tendon>{}</tendon><actuator>{}</actuator></mujoco>"#,
        r#"<fixed springyield="1"><joint joint="h" coef="1"/></fixed>"#.repeat(2),
        r#"<general gaintype="so3" biastype="so3" dyntype="none" gainprm="0" input="quat" joint="h"/>"#
            .repeat(2)
    );
    let err_key_ctrl = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": key_ctrl_plastic_bomb }),
    );
    assert!(err_key_ctrl.contains("safety limit"), "got: {err_key_ctrl}");

    // `sim_inspect_model` lists `0..nactuator` (not `0..nu`) for multi-input and 0-input actuators.
    let ori_insp = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": r#"<mujoco><worldbody><body name="b"><joint name="j" type="ball"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><orientation name="ori" joint="j" input="quat" kp="1"/></actuator></mujoco>"#
        }),
    );
    assert_eq!(ori_insp["dimensions"]["nactuator"], 1);
    assert_eq!(ori_insp["dimensions"]["nu"], 4);
    assert_eq!(ori_insp["actuators"], json!(["ori"]));

    let dc_insp = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><actuator><dcmotor name="dc0" joint="h" input="none" motorconst="1" resistance="1"/></actuator></mujoco>"#
        }),
    );
    assert_eq!(dc_insp["dimensions"]["nactuator"], 1);
    assert_eq!(dc_insp["dimensions"]["nu"], 0);
    assert_eq!(dc_insp["actuators"], json!(["dc0"]));

    // Case-insensitive `<ROBOT>` URDF root honors `<mujoco><size memory="1M"/>`.
    let upper_urdf = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": r#"<ROBOT name="r"><mujoco><size memory="1M"/></mujoco><link name="base"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link></ROBOT>"#,
            "format": "urdf"
        }),
    );
    assert_eq!(upper_urdf["dimensions"]["nbody"], 1);

    // Format/root-element mismatch rejected (no silent MJCF->URDF fallback).
    let err_urdf_as_mjcf = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": r#"<robot name="r"><link name="l"/></robot>"# }),
    );
    assert!(
        err_urdf_as_mjcf.contains("MJCF model root"),
        "got: {err_urdf_as_mjcf}"
    );
    let err_mjcf_as_urdf = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": "<mujoco><worldbody/></mujoco>", "format": "urdf" }),
    );
    assert!(
        err_mjcf_as_urdf.contains("URDF model root"),
        "got: {err_mjcf_as_urdf}"
    );

    // `<frame>` replication, long `name`/`sep`, `<plugin>`, `nB`, and broom-tree `nD` guards.
    let frame_bomb = format!(
        r#"<mujoco><worldbody><replicate count="1024">{}</replicate></worldbody></mujoco>"#,
        "<frame/>".repeat(15)
    );
    assert!(
        call_tool_err(&server, "sim_inspect_model", json!({ "xml": frame_bomb }))
            .contains("safety limit")
    );
    let long_name_xml = format!(
        r#"<mujoco><worldbody><replicate count="10"><body name="{}"><geom type="sphere" size="0.1"/></body></replicate></worldbody></mujoco>"#,
        "n".repeat(300)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": long_name_xml })
        )
        .contains("safety limit")
    );
    let long_sep_xml = format!(
        r#"<mujoco><worldbody><replicate count="10" sep="{}"><body name="b"><geom type="sphere" size="0.1"/></body></replicate></worldbody></mujoco>"#,
        "s".repeat(300)
    );
    assert!(
        call_tool_err(&server, "sim_inspect_model", json!({ "xml": long_sep_xml }))
            .contains("safety limit")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": r#"<mujoco><worldbody><body><plugin plugin="p"/></body></worldbody></mujoco>"# })
        )
        .contains("disabled in sandboxed MCP mode")
    );
    let nb_bomb = format!(
        r#"<mujoco><size memory="1M"/><worldbody><body name="p"><geom type="sphere" size="0.1"/>{}<replicate count="400"><body/></replicate></body></worldbody></mujoco>"#,
        r#"<joint type="hinge"/>"#.repeat(1_700)
    );
    assert!(
        call_tool_err(&big_server, "sim_inspect_model", json!({ "xml": nb_bomb }))
            .contains("safety limit")
    );
    let broom_nd_bomb = format!(
        r#"<mujoco><size memory="1M"/><worldbody><body name="p"><geom type="sphere" size="0.1"/>{}<replicate count="450"><body><joint type="hinge"/><geom type="sphere" size="0.1"/></body></replicate></body></worldbody></mujoco>"#,
        r#"<joint type="hinge"/>"#.repeat(1_200)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": broom_nd_bomb })
        )
        .contains("safety limit")
    );

    // `<replicate count="1">` depth/count, `<default>`/`<material>` cloning, SDF face cap,
    // per-tag attribute count cap, XML nesting depth cap, and URDF `<link>` cap.
    let nested_rep_one = format!(
        "<mujoco><worldbody>{}<geom type=\"sphere\" size=\"0.1\"/>{}</worldbody></mujoco>",
        r#"<replicate count="1" sep="abcd">"#.repeat(5),
        "</replicate>".repeat(5)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": nested_rep_one })
        )
        .contains("safety limit")
    );
    let flat_rep_ones = format!(
        "<mujoco><worldbody>{}</worldbody></mujoco>",
        r#"<replicate count="1"/>"#.repeat(130)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flat_rep_ones })
        )
        .contains("safety limit")
    );
    let long_default_mat = format!(
        r#"<mujoco><default><geom material="{}"/></default><worldbody/></mujoco>"#,
        "m".repeat(300)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": long_default_mat })
        )
        .contains("safety limit")
    );
    let mut many_defaults = String::from("<mujoco><default>");
    for k in 0..260 {
        write!(many_defaults, r#"<default class="d{k}"/>"#).expect("format default");
    }
    many_defaults.push_str("</default><worldbody/></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": many_defaults })
        )
        .contains("safety limit")
    );
    let deep_defaults = format!(
        "<mujoco>{}{}</mujoco>",
        "<default>".repeat(18),
        "</default>".repeat(18)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": deep_defaults })
        )
        .contains("safety limit")
    );
    let mut many_materials = String::from("<mujoco><asset>");
    for k in 0..1_030 {
        write!(many_materials, r#"<material name="m{k}"/>"#).expect("format material");
    }
    many_materials.push_str("</asset><worldbody/></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": many_materials })
        )
        .contains("safety limit")
    );
    let sdf_face_bomb = format!(
        r#"<mujoco><asset><mesh name="m" inertia="convex" vertex="-1 -1 -1 1 -1 -1 -1 1 -1 -1 -1 1" face="0 1 2 0 2 3 0 3 1 {}"/></asset><worldbody><geom type="sdf" mesh="m"/></worldbody></mujoco>"#,
        "1 2 3 ".repeat(2_500).trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": sdf_face_bomb })
        )
        .contains("safety limit")
    );
    let mut many_attrs = String::from("<mujoco");
    for k in 0..135 {
        write!(many_attrs, r#" a{k}="0""#).expect("format attr");
    }
    many_attrs.push_str("/>");
    assert!(
        call_tool_err(&server, "sim_inspect_model", json!({ "xml": many_attrs }))
            .contains("safety limit")
    );
    let deep_bodies = format!(
        "<mujoco><worldbody>{}{}</worldbody></mujoco>",
        "<body>".repeat(70),
        "</body>".repeat(70)
    );
    assert!(
        call_tool_err(&server, "sim_inspect_model", json!({ "xml": deep_bodies }))
            .contains("safety limit")
    );
    let mut many_urdf_links = String::from(r#"<robot name="r">"#);
    for k in 0..260 {
        write!(many_urdf_links, r#"<link name="l{k}"/>"#).expect("format link");
    }
    many_urdf_links.push_str("</robot>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": many_urdf_links, "format": "urdf" })
        )
        .contains("safety limit")
    );

    // Rangefinder × geom × hfield/mesh raycast work, body-distance sensor work,
    // mesh hull O(V^2) work, 3-pass SDF octree work, fusestatic O(B^2), and rollout work.
    let rf_hfield_bomb = r#"<mujoco><asset><hfield name="h" nrow="10000" ncol="100" size="1 1 1 0.1"/></asset><worldbody><replicate count="200"><geom type="hfield" hfield="h" contype="0" conaffinity="0"/></replicate><body><camera name="c" resolution="64 64"/></body></worldbody><sensor><rangefinder camera="c"/></sensor></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": rf_hfield_bomb })
        )
        .contains("safety limit")
    );
    let body_dist_bomb = r#"<mujoco><worldbody><body name="b1"><replicate count="500"><geom type="sphere" size="0.1"/></replicate></body><body name="b2"><replicate count="500"><geom type="sphere" size="0.1"/></replicate></body></worldbody><sensor><distance body1="b1" body2="b2"/><distance body1="b1" body2="b2"/><distance body1="b1" body2="b2"/></sensor></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": body_dist_bomb })
        )
        .contains("safety limit")
    );
    let big_hull_mesh = format!(
        r#"<mujoco><asset><mesh name="m" vertex="{}"/></asset><worldbody/></mujoco>"#,
        "0 0 0 ".repeat(2_100).trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": big_hull_mesh })
        )
        .contains("safety limit")
    );
    let multi_wedge_hull = format!(
        "<mujoco><asset>{}</asset><worldbody/></mujoco>",
        r#"<mesh builtin="wedge" params="30 30 179 89 0"/>"#.repeat(6)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": multi_wedge_hull })
        )
        .contains("safety limit")
    );
    let sdf_multipass = format!(
        r#"<mujoco><compiler discardvisual="true" fusestatic="true"/><asset><mesh name="m" inertia="convex" vertex="-1 -1 -1 1 -1 -1 -1 1 -1 -1 -1 1" face="0 1 2 0 2 3 0 3 1 {}"/></asset><worldbody><geom type="sdf" mesh="m"/></worldbody></mujoco>"#,
        "1 2 3 ".repeat(100).trim()
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sdf_multipass })
        )
        .contains("safety limit")
    );
    let fusestatic_bomb = r#"<mujoco><compiler fusestatic="true"/><worldbody><replicate count="300"><body/></replicate></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": fusestatic_bomb })
        )
        .contains("safety limit")
    );
    let heavy_rollout_xml = r#"<mujoco><worldbody><replicate count="60"><geom type="box" size="0.1 0.1 0.1"/></replicate><body><joint type="hinge"/><replicate count="60"><geom type="box" size="0.1 0.1 0.1"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_step_rollout",
            json!({ "xml": heavy_rollout_xml, "n_steps": 100_000 })
        )
        .contains("safety limit")
    );

    // Heightfield full-grid raycast/collision/distance, enclosed insidesite Hausdorff,
    // narrowphase `conbuffer` OOM, `PGS`+equality+`RK4` solver hang, and mesh-site `<touch>`.
    let rf_hfield_pad_bomb = format!(
        r#"<mujoco><asset><hfield name="h" nrow="200" ncol="200" size="0.001 0.001 0.001 0.001"/></asset><worldbody><geom type="hfield" hfield="h" contype="0" conaffinity="0"/><site name="s" pos="0 0 1e9" zaxis="0 0 -1"/></worldbody><sensor>{}</sensor></mujoco>"#,
        r#"<rangefinder site="s"/>"#.repeat(50)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": rf_hfield_pad_bomb })
        )
        .contains("safety limit")
    );
    let hfield_body_dist_bomb = r#"<mujoco><asset><hfield name="h" nrow="100" ncol="100" size="1 1 10 0.1"/></asset><worldbody><body name="b1"><geom type="hfield" hfield="h" contype="0" conaffinity="0"/></body><body name="b2"><geom type="sphere" size="0.01" pos="10 10 10"/></body></worldbody><sensor><distance body1="b1" body2="b2" cutoff="11.5"/></sensor></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": hfield_body_dist_bomb })
        )
        .contains("safety limit")
    );
    let hfield_coll_bomb = r#"<mujoco><asset><hfield name="h" nrow="200" ncol="200" size="1 1 10 0.1"/></asset><worldbody><replicate count="30"><geom type="hfield" hfield="h"/></replicate><body><freejoint/><replicate count="30"><geom type="sphere" size="0.01" pos="10 10 10" margin="11.5"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": hfield_coll_bomb })
        )
        .contains("safety limit")
    );
    let insidesite_bomb = format!(
        r#"<mujoco><option ccd_iterations="1000" ccd_tolerance="0"/><worldbody><site name="s" type="sphere" size="1"/><replicate count="100"><geom type="ellipsoid" size="2 1 1.5" contype="0" conaffinity="0"/></replicate></worldbody><sensor>{}</sensor></mujoco>"#,
        r#"<insidesite enclosed="true" objtype="xbody" objname="world" site="s"/>"#.repeat(10)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": insidesite_bomb })
        )
        .contains("safety limit")
    );
    let conbuffer_box_bomb = r#"<mujoco><size memory="64M"/><worldbody><replicate count="200"><geom type="box" size="1 1 1"/></replicate><body><freejoint/><replicate count="200"><geom type="box" size="1 1 1"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": conbuffer_box_bomb })
        )
        .contains("safety limit")
    );
    let pgs_weld_bomb = format!(
        r#"<mujoco><size memory="64M"/><option solver="PGS" jacobian="dense" iterations="1000" tolerance="0" integrator="RK4"/><compiler><lengthrange mode="all" inttotal="40" timestep="0.02"/></compiler><worldbody><body name="b1"><joint name="j1" type="slide"/><geom type="sphere" size="0.1" mass="1"/></body><body name="b2"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody><equality>{}</equality><actuator><motor joint="j1"/></actuator></mujoco>"#,
        r#"<weld body1="b2" body2="world"/>"#.repeat(400)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": pgs_weld_bomb })
        )
        .contains("safety limit")
    );
    let touch_mesh_site_bomb = format!(
        r#"<mujoco><asset><mesh name="m" inertia="convex" vertex="-1 -1 -1 1 -1 -1 -1 1 -1 -1 -1 1" face="0 1 2 0 2 3 0 3 1 {}"/></asset><worldbody><replicate count="20"><geom type="sphere" size="1"/></replicate><body name="b"><freejoint/><geom type="sphere" size="1"/><site name="ts" type="mesh" mesh="m"/></body></worldbody><sensor>{}</sensor></mujoco>"#,
        "1 2 3 ".repeat(1_000).trim(),
        r#"<touch site="ts"/>"#.repeat(50)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": touch_mesh_site_bomb })
        )
        .contains("safety limit")
    );

    // Explicit `<pair>` hfield amplification, smooth ellipsoid EPA, `nconmax="0"` bypass,
    // dense Newton Cholesky `O(nv^3/3)`, `implicit` LU `O(nv*chain^2/3)`, `<equality><flex>`,
    // and `Plane×Flex` `conbuffer` bounds.
    let dup_pair_hfield = format!(
        r#"<mujoco><size memory="1M"/><asset><hfield name="h" nrow="256" ncol="256" size="1 1 1 0.1"/></asset><worldbody><geom name="hg" type="hfield" hfield="h"/><body name="b" pos="0 0 -1.5"><freejoint/><geom name="eg" type="ellipsoid" size="2 2 0.01"/></body></worldbody><contact>{}</contact></mujoco>"#,
        r#"<pair geom1="hg" geom2="eg"/>"#.repeat(50)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": dup_pair_hfield })
        )
        .contains("safety limit")
    );
    let ellipsoid_epa_bomb = r#"<mujoco><option ccd_iterations="1000" ccd_tolerance="0" iterations="1" ls_iterations="1"/><worldbody><replicate count="200"><geom type="ellipsoid" size="1 0.8 0.6"/></replicate><body name="b"><freejoint/><replicate count="200"><geom type="ellipsoid" size="0.9 0.7 0.5"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": ellipsoid_epa_bomb })
        )
        .contains("safety limit")
    );
    let nconmax_zero_pgs = r#"<mujoco><size memory="64M" nconmax="0"/><option solver="PGS" jacobian="dense" iterations="1000" noslip_iterations="1000" tolerance="0"/><worldbody><replicate count="25"><geom type="sphere" size="1"/></replicate><body><freejoint/><replicate count="24"><geom type="sphere" size="1"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": nconmax_zero_pgs })
        )
        .contains("safety limit")
    );
    let dense_chol_bomb = r#"<mujoco><size memory="64M"/><option solver="Newton" jacobian="dense" iterations="1" ls_iterations="1" tolerance="0"/><worldbody><replicate count="400"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><equality><weld body1="world"/></equality></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": dense_chol_bomb })
        )
        .contains("safety limit")
    );
    let mut implicit_chain = String::from(r#"<mujoco><option integrator="implicit"/><worldbody>"#);
    for _ in 0..50 {
        implicit_chain.push_str(r#"<body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1"/>"#);
    }
    implicit_chain.push_str(&"</body>".repeat(50));
    implicit_chain.push_str("</worldbody></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": implicit_chain })
        )
        .contains("safety limit")
    );
    let flex_eq_bomb = format!(
        r#"<mujoco><size memory="64M" nconmax="0"/><option solver="PGS" jacobian="dense" iterations="1000" noslip_iterations="1000" tolerance="0"/><worldbody><replicate count="40"><body><joint type="slide"/><joint type="slide"/><joint type="slide"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><deformable><flex name="f" dim="3" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="{}"/></deformable><equality>{}</equality></mujoco>"#,
        "0 1 2 3 ".repeat(60).trim(),
        r#"<flex flex="f"/>"#.repeat(12)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flex_eq_bomb })
        )
        .contains("safety limit")
    );
    let plane_flex_conbuf = format!(
        r#"<mujoco><worldbody><replicate count="300"><geom type="plane" size="1 1 0.1"/></replicate></worldbody><deformable><flex name="f" dim="1" body="world" vertex="{}" element="0 1"/></deformable></mujoco>"#,
        "0 0 0 ".repeat(900).trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": plane_flex_conbuf })
        )
        .contains("safety limit")
    );

    // Hfield×ellipsoid prism EPA, Flex×Flex ElemElem EPA, `ccd_iterations` cap, sensor `ccd_iters^2`,
    // `iterations="0"` PGS/Newton/discrete/diagexact, sparse cross-tree tendon clique,
    // `primalnoslip`, quadratic `<equality><flexstrain>`, and disabled `ipc`/`speculative` flags.
    let hfield_epa_prism_bomb = r#"<mujoco><asset><hfield name="h" nrow="220" ncol="220" size="1 1 1 0.1"/></asset><worldbody><geom type="hfield" hfield="h"/><body><freejoint/><geom type="ellipsoid" size="1 0.8 0.6"/></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": hfield_epa_prism_bomb })
        )
        .contains("safety limit")
    );
    let flex_elem_epa_bomb = format!(
        r#"<mujoco><option ccd_iterations="100"/><worldbody/><deformable><flex name="f" dim="2" body="world" vertex="0 0 0 1 0 0 0 1 0" element="{}"/></deformable></mujoco>"#,
        "0 1 2 ".repeat(120).trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flex_elem_epa_bomb })
        )
        .contains("safety limit")
    );
    let pgs_zero_iter_ar_bomb = format!(
        r#"<mujoco><option solver="PGS" jacobian="dense" iterations="0"/><worldbody><body name="b1"><freejoint/><geom type="sphere" size="0.1"/></body><body name="b2"><freejoint/><geom type="sphere" size="0.1"/></body></worldbody><equality>{}</equality></mujoco>"#,
        r#"<weld body1="b1" body2="world"/>"#.repeat(460)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": pgs_zero_iter_ar_bomb })
        )
        .contains("safety limit")
    );
    let newton_zero_iter_chol_bomb = r#"<mujoco><option solver="Newton" jacobian="dense" iterations="0"/><worldbody><replicate count="100"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><equality><weld body1="world"/></equality></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": newton_zero_iter_chol_bomb })
        )
        .contains("safety limit")
    );
    let discrete_zero_nefc_bomb = r#"<mujoco><option integrator="discrete" solver="Newton" jacobian="dense" iterations="0"/><worldbody><replicate count="100"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1"/></body></replicate></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": discrete_zero_nefc_bomb })
        )
        .contains("safety limit")
    );
    let mut sparse_clique_tendon_bomb = String::from(
        r#"<mujoco><option solver="Newton" jacobian="sparse" iterations="100"/><worldbody>"#,
    );
    let hinges50 = r#"<joint type="hinge"/>"#.repeat(50);
    for i in 0..32 {
        use std::fmt::Write as _;
        write!(
            sparse_clique_tendon_bomb,
            r#"<body>{hinges50}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    sparse_clique_tendon_bomb.push_str("</worldbody><tendon><spatial>");
    for i in 0..32 {
        use std::fmt::Write as _;
        write!(sparse_clique_tendon_bomb, r#"<site site="s{i}"/>"#).expect("write");
    }
    sparse_clique_tendon_bomb.push_str("</spatial></tendon></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": sparse_clique_tendon_bomb })
        )
        .contains("safety limit")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": r#"<mujoco><option integrator="discrete"><flag ipc="enable"/></option><worldbody/></mujoco>"# })
        )
        .contains("disabled in sandboxed MCP mode")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": r#"<mujoco><option><flag speculative="enable"/></option><worldbody/></mujoco>"# })
        )
        .contains("disabled in sandboxed MCP mode")
    );
    let primalnoslip_bomb = r#"<mujoco><option solver="Newton" jacobian="dense" iterations="10" noslip_iterations="1000"><flag primalnoslip="enable"/></option><worldbody><replicate count="15"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><equality><weld body1="world"/></equality></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": primalnoslip_bomb })
        )
        .contains("safety limit")
    );
    let diagexact_bomb = format!(
        r#"<mujoco><option solver="Newton" jacobian="dense" iterations="0"><flag diagexact="enable"/></option><worldbody><body name="b1"><freejoint/><geom type="sphere" size="0.1"/></body><body name="b2"><freejoint/><geom type="sphere" size="0.1"/></body></worldbody><equality>{}</equality></mujoco>"#,
        r#"<weld body1="b1" body2="world"/>"#.repeat(460)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": diagexact_bomb })
        )
        .contains("safety limit")
    );
    let sensor_ccd_sq_bomb = format!(
        r#"<mujoco><worldbody><geom name="e1" type="ellipsoid" size="1 0.8 0.6"/><geom name="e2" type="ellipsoid" size="0.9 0.7 0.5"/></worldbody><sensor>{}</sensor></mujoco>"#,
        r#"<distance geom1="e1" geom2="e2"/>"#.repeat(900)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": sensor_ccd_sq_bomb })
        )
        .contains("safety limit")
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": r#"<mujoco><option ccd_iterations="101"/><worldbody/></mujoco>"# })
        )
        .contains("safety limit")
    );
    let flexstrain_quad_eq_bomb = format!(
        r#"<mujoco><option solver="PGS" jacobian="dense" iterations="1" noslip_iterations="0"/><worldbody><replicate count="20"><body><joint type="slide"/><joint type="slide"/><joint type="slide"/><geom type="sphere" size="0.1"/></body></replicate></worldbody><deformable><flex name="f" dim="3" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="{}"/></deformable><equality><flexstrain flex="f"/></equality></mujoco>"#,
        "0 1 2 3 ".repeat(20).trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flexstrain_quad_eq_bomb })
        )
        .contains("safety limit")
    );

    // Spatial tendon cylinder-chain wrap cap & cubic budget, discrete wide-actuator clique,
    // PGS + primalnoslip dual noslip, compile-time `set_compiled_const` (`make_tendon_sparse`
    // + `set_inertia0`/`set_damp_ratio`), discrete CG rank-1 matvecs, URDF `<dynamics>`/`<limit>`,
    // and MJCF `free` joint 6x frictionloss.
    let spatial_chain_run_bomb = format!(
        r#"<mujoco><worldbody><geom name="c0" type="cylinder" size="0.1 0.1"/><site name="s0"/><site name="s1"/></worldbody><tendon><spatial><site site="s0"/>{}<site site="s1"/></spatial></tendon></mujoco>"#,
        r#"<geom geom="c0"/>"#.repeat(9)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": spatial_chain_run_bomb })
        )
        .contains("safety limit")
    );
    let spatial_chain_many_bomb = format!(
        r#"<mujoco><worldbody><geom name="c0" type="cylinder" size="0.1 0.1"/><site name="s0"/><site name="s1"/></worldbody><tendon>{}</tendon></mujoco>"#,
        format!(
            r#"<spatial><site site="s0"/>{}<site site="s1"/></spatial>"#,
            r#"<geom geom="c0"/>"#.repeat(8)
        )
        .repeat(400)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": spatial_chain_many_bomb })
        )
        .contains("safety limit")
    );
    let mut discrete_wide_act_bomb = String::from(
        r#"<mujoco><option integrator="discrete" solver="Newton" jacobian="sparse" iterations="0"/><worldbody>"#,
    );
    for i in 0..40 {
        use std::fmt::Write as _;
        write!(
            discrete_wide_act_bomb,
            r#"<body>{hinges50}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    discrete_wide_act_bomb.push_str("</worldbody><actuator>");
    for i in 0..39 {
        use std::fmt::Write as _;
        write!(
            discrete_wide_act_bomb,
            r#"<general site="s{i}" refsite="s39"/>"#
        )
        .expect("write");
    }
    discrete_wide_act_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_wide_act_bomb })
        )
        .contains("safety limit")
    );
    let pgs_primalnoslip_bomb = format!(
        r#"<mujoco><option solver="PGS" jacobian="dense" iterations="0" noslip_iterations="1000"><flag primalnoslip="enable"/></option><worldbody><body><joint name="j0" type="hinge"/><joint name="j1" type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody><tendon>{}</tendon></mujoco>"#,
        r#"<fixed frictionloss="1"><joint joint="j0" coef="1"/></fixed>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": pgs_primalnoslip_bomb })
        )
        .contains("safety limit")
    );
    let mut compile_tendon_sparse_bomb =
        String::from(r#"<mujoco><option iterations="0"/><worldbody>"#);
    let long_chain_joints = r#"<joint type="hinge"/>"#.repeat(250);
    for i in 0..8 {
        use std::fmt::Write as _;
        write!(
            compile_tendon_sparse_bomb,
            r#"<body>{long_chain_joints}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    compile_tendon_sparse_bomb.push_str("</worldbody><tendon><spatial>");
    compile_tendon_sparse_bomb.push_str(&r#"<site site="s0"/>"#.repeat(1_000));
    compile_tendon_sparse_bomb.push_str("</spatial></tendon></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": compile_tendon_sparse_bomb })
        )
        .contains("safety limit")
    );
    let mut compile_inertia_damp_bomb = String::from(
        r#"<mujoco><option iterations="0"/><compiler><lengthrange mode="none"/></compiler><worldbody>"#,
    );
    let stem_joints = r#"<joint type="hinge"/>"#.repeat(10);
    for _ in 0..25 {
        compile_inertia_damp_bomb.push_str("<body>");
        compile_inertia_damp_bomb.push_str(&stem_joints);
    }
    compile_inertia_damp_bomb.push_str(
        r#"<replicate count="200"><body><joint name="jl" type="hinge"/><joint type="hinge"/><joint type="hinge"/></body></replicate>"#,
    );
    compile_inertia_damp_bomb.push_str(&"</body>".repeat(25));
    compile_inertia_damp_bomb.push_str("</worldbody><actuator>");
    compile_inertia_damp_bomb
        .push_str(&r#"<position joint="jl" kp="1" dampratio="1"/>"#.repeat(2_000));
    compile_inertia_damp_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": compile_inertia_damp_bomb })
        )
        .contains("safety limit")
    );
    let mut discrete_cg_rank1_bomb = String::from(
        r#"<mujoco><option integrator="discrete" solver="CG" iterations="1000"/><worldbody>"#,
    );
    for i in 0..25 {
        use std::fmt::Write as _;
        write!(
            discrete_cg_rank1_bomb,
            r#"<body>{stem_joints}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    discrete_cg_rank1_bomb.push_str("</worldbody><tendon>");
    discrete_cg_rank1_bomb.push_str(
        &r#"<spatial stiffness="100"><site site="s0"/><site site="s1"/></spatial>"#.repeat(120),
    );
    discrete_cg_rank1_bomb.push_str("</tendon><actuator>");
    discrete_cg_rank1_bomb.push_str(&r#"<general site="s0" refsite="s1"/>"#.repeat(200));
    discrete_cg_rank1_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_cg_rank1_bomb })
        )
        .contains("safety limit")
    );
    let mut urdf_dyn_lim_bomb = String::from(
        r#"<robot name="r"><mujoco><option solver="Newton" jacobian="dense" iterations="1000"/></mujoco><link name="l0"/>"#,
    );
    for i in 1..255 {
        use std::fmt::Write as _;
        write!(
            urdf_dyn_lim_bomb,
            r#"<link name="l{i}"/><joint name="j{i}" type="revolute"><parent link="l0"/><child link="l{i}"/><dynamics friction="1"/><limit lower="0.1" upper="1"/></joint>"#
        )
        .expect("write");
    }
    urdf_dyn_lim_bomb.push_str("</robot>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": urdf_dyn_lim_bomb, "format": "urdf" })
        )
        .contains("safety limit")
    );
    let freejoint_friction_6x_bomb = r#"<mujoco><option solver="PGS" jacobian="dense" iterations="0" noslip_iterations="1000"/><worldbody><replicate count="155"><body><joint type="free" frictionloss="1"/></body></replicate></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": freejoint_friction_6x_bomb })
        )
        .contains("safety limit")
    );

    // Implicit/implicitfast/discrete velocity derivatives (`ellipsoid_fluid`, `rne_vel`,
    // wide-actuator `add_jtbj_sparse`), Mesh-SDF narrowphase & `<geomdist>` sensor budgets,
    // 64-face SDF octree cap, primalnoslip `arena_nefc_cap`, and sparse PGS 4M `AR` symbolic budget.
    let fluid_chain_joints = r#"<joint type="hinge"/>"#.repeat(350);
    let implicitfast_fluid_bomb = format!(
        r#"<mujoco><option integrator="implicitfast" density="1.2" viscosity="0.1" solver="CG" iterations="0"/><worldbody><body>{fluid_chain_joints}<replicate count="512"><geom type="sphere" size="0.1" contype="0" conaffinity="0" fluidshape="ellipsoid"/></replicate></body></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": implicitfast_fluid_bomb })
        )
        .contains("safety limit")
    );
    let discrete_fluid_bomb = format!(
        r#"<mujoco><option integrator="discrete" density="1.2" solver="CG" iterations="0"/><worldbody><body>{fluid_chain_joints}<replicate count="512"><geom type="sphere" size="0.1" contype="0" conaffinity="0" fluidshape="ellipsoid"/></replicate></body></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_fluid_bomb })
        )
        .contains("safety limit")
    );
    let mut implicit_rne_vel_bomb = String::from(
        r#"<mujoco><option integrator="implicit" solver="CG" iterations="0"/><worldbody>"#,
    );
    for _ in 0..25 {
        implicit_rne_vel_bomb.push_str("<body>");
        implicit_rne_vel_bomb.push_str(&stem_joints);
    }
    implicit_rne_vel_bomb.push_str(
        r#"<replicate count="200"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/></body></replicate>"#,
    );
    implicit_rne_vel_bomb.push_str(&"</body>".repeat(25));
    implicit_rne_vel_bomb.push_str("</worldbody></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": implicit_rne_vel_bomb })
        )
        .contains("safety limit")
    );
    let mut implicitfast_act_vel_bomb = String::from(
        r#"<mujoco><option integrator="implicitfast" solver="CG" iterations="0"/><worldbody>"#,
    );
    for i in 0..20 {
        use std::fmt::Write as _;
        write!(
            implicitfast_act_vel_bomb,
            r#"<body>{stem_joints}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    implicitfast_act_vel_bomb.push_str("</worldbody><actuator>");
    implicitfast_act_vel_bomb
        .push_str(&r#"<orientation kv="1" site="s1" refsite="s0"/>"#.repeat(500));
    implicitfast_act_vel_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": implicitfast_act_vel_bomb })
        )
        .contains("safety limit")
    );
    let cube_mesh = r#"<mesh name="m" vertex="-1 -1 -1 1 -1 -1 1 1 -1 -1 1 -1 -1 -1 1 1 -1 1 1 1 1 -1 1 1" face="0 2 1 0 3 2 4 5 6 4 6 7 0 1 5 0 5 4 2 3 7 2 7 6 0 4 7 0 7 3 1 2 6 1 6 5"/>"#;
    let sdf_mesh_coll_bomb = format!(
        r#"<mujoco><option ccd_iterations="1" iterations="0" solver="CG"/><asset>{cube_mesh}</asset><worldbody><body><joint type="hinge"/><geom type="sdf" mesh="m"/></body><body><joint type="hinge"/><replicate count="250"><geom type="mesh" mesh="m"/></replicate></body></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sdf_mesh_coll_bomb })
        )
        .contains("safety limit")
    );
    let sdf_geomdist_bomb = format!(
        r#"<mujoco><option ccd_iterations="1"/><asset>{cube_mesh}</asset><worldbody><geom name="gs" type="sdf" mesh="m"/><geom name="gm" type="mesh" mesh="m"/></worldbody><sensor>{}</sensor></mujoco>"#,
        r#"<distance geom1="gm" geom2="gs"/>"#.repeat(50)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": sdf_geomdist_bomb })
        )
        .contains("safety limit")
    );
    let sdf_octree_65_bomb = format!(
        r#"<mujoco><asset><mesh name="m" inertia="convex" vertex="-1 -1 -1 1 -1 -1 -1 1 -1 -1 -1 1" face="{}"/></asset><worldbody><geom type="sdf" mesh="m"/></worldbody></mujoco>"#,
        "0 1 2 ".repeat(65).trim()
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sdf_octree_65_bomb })
        )
        .contains("safety limit")
    );
    let cg_primalnoslip_cap_bomb = r#"<mujoco><size memory="64M"/><option solver="CG" iterations="150" ls_iterations="50" noslip_iterations="1" ccd_iterations="1"><flag primalnoslip="enable"/></option><worldbody><body><joint type="hinge"/><replicate count="125"><geom type="box" size="1 1 1" condim="6"/></replicate></body><body><joint type="hinge"/><replicate count="125"><geom type="box" size="1 1 1" condim="6"/></replicate></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": cg_primalnoslip_cap_bomb })
        )
        .contains("safety limit")
    );
    let sparse_pgs_4m_bomb = r#"<mujoco><size memory="4M"/><option solver="PGS" iterations="0"/><worldbody><replicate count="80"><body><joint type="hinge"/><geom type="sphere" size="1"/></body></replicate></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sparse_pgs_4m_bomb })
        )
        .contains("safety limit")
    );

    // `transmission` (`TrnType::Body` & dense `Site`), `tendon_armature` + dense `tendon_dot`,
    // `<spool>` chain cap, dense `add_jtbj` fluid derivatives, `passive::adhesion`, and
    // `solver="CG" iterations="0"` `efc_J` baseline floor.
    let body_trn_joints = r#"<joint type="hinge"/>"#.repeat(20);
    let adhesion_body_trn_bomb = format!(
        r#"<mujoco><size memory="24M"/><option jacobian="dense" solver="CG" iterations="0"/><worldbody><body name="b1">{body_trn_joints}<replicate count="256"><geom type="sphere" size="0.1" margin="0.2" gap="0.2"/></replicate></body><body name="b2">{body_trn_joints}<replicate count="256"><geom type="sphere" size="0.1" pos="0 0 0.25" margin="0.2" gap="0.2"/></replicate></body><replicate count="8"><body>{body_trn_joints}</body></replicate></worldbody><actuator>{}</actuator></mujoco>"#,
        r#"<adhesion body="b1"/>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": adhesion_body_trn_bomb })
        )
        .contains("safety limit")
    );
    let site_trn_joints = r#"<joint type="hinge"/>"#.repeat(30);
    let site_trn_rollout_bomb = format!(
        r#"<mujoco><worldbody><body>{site_trn_joints}<site name="s1"/><site name="s2"/><geom type="sphere" size="0.1" mass="1"/></body><replicate count="9"><body>{site_trn_joints}<geom type="sphere" size="0.1" mass="1"/></body></replicate></worldbody><actuator>{}</actuator></mujoco>"#,
        r#"<general site="s1" refsite="s2" gear="1 0 0 1 0 0"/>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": site_trn_rollout_bomb, "n_steps": 20 })
        )
        .contains("safety limit")
    );
    let arm_chain_joints = r#"<joint type="hinge"/>"#.repeat(25);
    let mut tendon_armature_bomb = String::from(
        r#"<mujoco><size memory="1M"/><option solver="CG" iterations="0"/><worldbody>"#,
    );
    for i in 0..40 {
        use std::fmt::Write as _;
        write!(
            tendon_armature_bomb,
            r#"<body>{arm_chain_joints}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    tendon_armature_bomb.push_str("</worldbody><tendon>");
    let mut single_arm_spatial = String::from(r#"<spatial armature="1">"#);
    for i in 0..40 {
        use std::fmt::Write as _;
        write!(single_arm_spatial, r#"<site site="s{i}"/>"#).expect("write");
    }
    single_arm_spatial.push_str("</spatial>");
    tendon_armature_bomb.push_str(&single_arm_spatial.repeat(120));
    tendon_armature_bomb.push_str("</tendon></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": tendon_armature_bomb })
        )
        .contains("safety limit")
    );
    let mut tendon_dot_dense_bomb = String::from(
        r#"<mujoco><size memory="1M"/><option jacobian="dense" solver="CG" iterations="0"/><worldbody>"#,
    );
    for i in 0..200 {
        use std::fmt::Write as _;
        write!(
            tendon_dot_dense_bomb,
            r#"<body>{stem_joints}<site name="s{i}"/></body>"#
        )
        .expect("write");
    }
    tendon_dot_dense_bomb.push_str("</worldbody><tendon>");
    let mut long_spatial = String::from(r#"<spatial armature="1">"#);
    for i in 0..200 {
        use std::fmt::Write as _;
        write!(long_spatial, r#"<site site="s{i}"/>"#).expect("write");
    }
    long_spatial.push_str("</spatial>");
    tendon_dot_dense_bomb.push_str(&long_spatial.repeat(17));
    tendon_dot_dense_bomb.push_str("</tendon></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": tendon_dot_dense_bomb })
        )
        .contains("safety limit")
    );
    let spool_chain_run_bomb = format!(
        r#"<mujoco><worldbody><geom name="c0" type="cylinder" size="0.1 0.1"/><site name="s0"/><site name="s1"/></worldbody><tendon><spatial><site site="s0"/>{}<site site="s1"/></spatial></tendon></mujoco>"#,
        r#"<spool geom="c0"/>"#.repeat(9)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": spool_chain_run_bomb })
        )
        .contains("safety limit")
    );
    let dense_fluid_joints = r#"<joint type="hinge"/>"#.repeat(16);
    let dense_fluid_deriv_bomb = format!(
        r#"<mujoco><size memory="1M"/><option jacobian="dense" integrator="implicitfast" density="1.2" viscosity="0.1" solver="CG" iterations="0"/><worldbody><body>{dense_fluid_joints}<replicate count="100"><geom type="sphere" size="0.1" contype="0" conaffinity="0" fluidshape="ellipsoid"/></replicate></body><replicate count="124"><body>{dense_fluid_joints}</body></replicate></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": dense_fluid_deriv_bomb })
        )
        .contains("safety limit")
    );
    let passive_adhesion_bomb = format!(
        r#"<mujoco><size memory="24M"/><option jacobian="dense" solver="CG" iterations="0"/><worldbody><body>{dense_fluid_joints}<replicate count="256"><geom type="sphere" size="0.1" margin="0.2" gap="0.2" adhesion="1"/></replicate></body><body>{dense_fluid_joints}<replicate count="256"><geom type="sphere" size="0.1" pos="0 0 0.25" margin="0.2" gap="0.2" adhesion="1"/></replicate></body><replicate count="123"><body>{dense_fluid_joints}</body></replicate></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": passive_adhesion_bomb })
        )
        .contains("safety limit")
    );
    let cg_zero_iter_efcj_bomb = format!(
        r#"<mujoco><size memory="64M"/><option jacobian="dense" solver="CG" iterations="0"/><worldbody><body name="b0">{dense_fluid_joints}<geom type="sphere" size="0.1" mass="1"/></body><body name="b1">{dense_fluid_joints}<geom type="sphere" size="0.1" mass="1"/></body><replicate count="123"><body>{dense_fluid_joints}<geom type="sphere" size="0.1" mass="1"/></body></replicate></worldbody><equality>{}</equality></mujoco>"#,
        r#"<weld body1="b0" body2="b1"/>"#.repeat(500)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": cg_zero_iter_efcj_bomb, "n_steps": 10 })
        )
        .contains("safety limit")
    );

    // Actuator `armature` tendon bypass, `<tendonactuatorfrc>` & `*limit*` sensor scans,
    // `actuator_gear_sum` damping/armature scans, interpolated quadratic `<flex>` FEM matvecs,
    // `nsite`/`ncam`/`nlight` RK4 kinematics floor, and sparse `TrnType::Body` `efc_j_width`.
    let act_armature_tendon_bomb = format!(
        r#"<mujoco><size memory="2M"/><option jacobian="dense" solver="CG" iterations="0"/><worldbody><site name="s0"/><body><joint type="hinge"/><site name="s1"/></body><replicate count="250"><body><freejoint/></body></replicate></worldbody><tendon><spatial name="t0">{}</spatial></tendon><actuator><motor tendon="t0" armature="1"/></actuator><sensor><force site="s0"/></sensor></mujoco>"#,
        r#"<site site="s0"/><site site="s1"/>"#.repeat(5_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": act_armature_tendon_bomb })
        )
        .contains("safety limit")
    );
    let tendonactfrc_scan_bomb = format!(
        r#"<mujoco><option solver="CG" iterations="0"/><worldbody><body><joint name="j0" type="hinge"/><geom type="sphere" size="0.1" mass="1"/></body></worldbody><tendon><fixed name="t0"><joint joint="j0" coef="1"/></fixed></tendon><actuator>{}</actuator><sensor>{}</sensor></mujoco>"#,
        r#"<motor joint="j0"/>"#.repeat(2_000),
        r#"<tendonactuatorfrc tendon="t0"/>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": tendonactfrc_scan_bomb, "n_steps": 100 })
        )
        .contains("safety limit")
    );
    let limit_sensor_scan_bomb = format!(
        r#"<mujoco><option solver="CG" iterations="0"/><worldbody><body><joint name="j0" type="hinge" limited="true" range="-1 1"/><geom type="sphere" size="0.1" mass="1"/></body></worldbody><tendon>{}</tendon><sensor>{}</sensor></mujoco>"#,
        r#"<fixed limited="true" range="1 2"><joint joint="j0" coef="1"/></fixed>"#.repeat(2_000),
        r#"<jointlimitpos joint="j0"/>"#.repeat(2_000)
    );
    let err_limit_scan = call_tool_err(
        &big_server,
        "sim_step_rollout",
        json!({ "xml": limit_sensor_scan_bomb, "n_steps": 50 }),
    );
    assert!(
        err_limit_scan.contains("safety limit"),
        "expected limit sensor scan guard, got: {err_limit_scan}"
    );
    let act_gear_sum_bomb = format!(
        r#"<mujoco><option integrator="RK4" solver="CG" iterations="0"/><worldbody><replicate count="6"><body><joint name="jg" type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><geom type="sphere" size="0.1" mass="1"/></body></replicate></worldbody><actuator>{}</actuator></mujoco>"#,
        r#"<motor joint="jg0" damping="1" armature="1"/>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": act_gear_sum_bomb, "n_steps": 500 })
        )
        .contains("safety limit")
    );
    let flex_interp_quad_bomb = format!(
        r#"<mujoco><size memory="0"/><option integrator="RK4" ccd_iterations="1"/><compiler><lengthrange mode="all" inttotal="3" timestep="0.01"/></compiler><worldbody><body name="b0"><joint name="j0" type="hinge"/><geom type="sphere" size="0.1" mass="1"/></body></worldbody><deformable>{}</deformable><actuator><motor joint="j0"/></actuator></mujoco>"#,
        r#"<flex dim="3" dof="quadratic" body="b0" element="0 1 2 3"/>"#.repeat(7)
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": flex_interp_quad_bomb })
        )
        .contains("safety limit")
    );
    let camlight_kin_bomb = r#"<mujoco><option integrator="RK4"/><worldbody><body name="b1"><joint type="hinge"/><geom type="sphere" size="0.1" mass="1"/></body><replicate count="500"><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><site pos="1 0 0"/><camera mode="fixed"/><camera mode="fixed"/><light/><light/></replicate></worldbody></mujoco>"#;
    let err_camlight = call_tool_err(
        &server,
        "sim_step_rollout",
        json!({ "xml": camlight_kin_bomb, "n_steps": 500 }),
    );
    assert!(
        err_camlight.contains("safety limit"),
        "expected camlight kinematics guard, got: {err_camlight}"
    );
    let mut sparse_body_trn_efc_bomb =
        String::from(r#"<mujoco><option solver="CG" iterations="0"/><worldbody>"#);
    for i in 0..60 {
        use std::fmt::Write as _;
        write!(
            sparse_body_trn_efc_bomb,
            r#"<body name="b{i}"><joint name="j{i}" type="hinge"/><geom type="sphere" size="0.1" mass="1"/></body>"#
        )
        .expect("write");
    }
    sparse_body_trn_efc_bomb.push_str("</worldbody><tendon>");
    let mut sixty_jnt_tendon =
        String::from(r#"<fixed limited="true" range="1 2" frictionloss="1">"#);
    for i in 0..60 {
        use std::fmt::Write as _;
        write!(sixty_jnt_tendon, r#"<joint joint="j{i}" coef="1"/>"#).expect("write");
    }
    sixty_jnt_tendon.push_str("</fixed>");
    sparse_body_trn_efc_bomb.push_str(&sixty_jnt_tendon.repeat(166));
    sparse_body_trn_efc_bomb.push_str("</tendon><actuator>");
    sparse_body_trn_efc_bomb.push_str(&r#"<adhesion body="b0"/>"#.repeat(2_000));
    sparse_body_trn_efc_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": sparse_body_trn_efc_bomb, "n_steps": 10 })
        )
        .contains("safety limit")
    );

    // `discrete` `flex_stiff_assemble_general`, `discrete` PCG `flex_interp_mul`,
    // `discrete` passive flex `eff_con_k_fill`, `<sensor><contact>` flex Jacobian pullback,
    // `discrete` `CG` `iterations="0"` `eff_chol_numeric_blocked`, `<sensor><tactile>` `ncon` scan,
    // and compile-time interpolated flex cell cap + cut-cell eigendecomp budget.
    let stiff_chain_joints = r#"<joint type="hinge"/>"#.repeat(300);
    let discrete_flex_stiff_bomb = format!(
        r#"<mujoco><option integrator="discrete" solver="Newton" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody><body name="b1">{stiff_chain_joints}</body></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="2 2 2" body="world" vertex="-1 -1 -1 20 -1 -1 -1 20 -1 -1 -1 20" element="0 1 2 3"/></deformable></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_flex_stiff_bomb })
        )
        .contains("safety limit")
    );
    let discrete_pcg_interp_bomb = r#"<mujoco><size memory="24K"/><option integrator="discrete" solver="CG" iterations="950" ls_iterations="0" ccd_iterations="1"/><worldbody><replicate count="200"><body><joint type="hinge"/></body></replicate></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="2 2 2" body="world" vertex="-1 -1 -1 20 -1 -1 -1 20 -1 -1 -1 20" element="0 1 2 3"/></deformable></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": discrete_pcg_interp_bomb })
        )
        .contains("safety limit")
    );
    let flex_con_joints = r#"<joint type="hinge"/>"#.repeat(15);
    let flex_verts900 = "0 0 0 ".repeat(900);
    let discrete_passive_conk_bomb = format!(
        r#"<mujoco><option integrator="discrete" solver="CG" iterations="1" ls_iterations="0" ccd_iterations="1"/><worldbody><geom type="plane" size="10 10 0.1"/><replicate count="27"><body>{flex_con_joints}</body></replicate></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="1 1 1" body="world" vertex="{}" element="0 1 2 3"><contact passive="true" selfcollide="none"/></flex></deformable></mujoco>"#,
        flex_verts900.trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_passive_conk_bomb })
        )
        .contains("safety limit")
    );
    let contact_flex_jac_bomb = format!(
        r#"<mujoco><option integrator="Euler" solver="CG" iterations="0" ccd_iterations="1"/><worldbody><geom type="plane" size="10 10 0.1"/><replicate count="27"><body>{flex_con_joints}</body></replicate></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="1 1 1" body="world" vertex="{}" element="0 1 2 3"/></deformable><sensor><contact data="linvel angvel" num="900"/><contact data="linvel angvel" num="900"/><contact data="linvel angvel" num="900"/></sensor></mujoco>"#,
        flex_verts900.trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": contact_flex_jac_bomb })
        )
        .contains("safety limit")
    );
    let discrete_cg_chol_bomb = r#"<mujoco><size memory="2M"/><option integrator="discrete" solver="CG" iterations="0" ccd_iterations="1"/><compiler><lengthrange mode="all" inttotal="0.3" timestep="0.01"/></compiler><worldbody><body name="b0"><joint name="j0" type="slide"/><joint type="slide"/><joint type="slide"/></body><replicate count="99"><body><joint type="slide"/><joint type="slide"/><joint type="slide"/></body></replicate></worldbody><deformable><flex name="f" dim="2" body="world" vertex="0 0 0 1 0 0 0 1 0" element="0 1 2"/></deformable><actuator><motor joint="j0"/></actuator></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": discrete_cg_chol_bomb })
        )
        .contains("safety limit")
    );
    let tactile_ncon_bomb = format!(
        r#"<mujoco><option solver="CG" iterations="0" ccd_iterations="1"/><asset>{cube_mesh}</asset><worldbody><replicate count="10"><body><joint type="slide"/><replicate count="25"><geom name="gb" type="box" size="1 1 1"/></replicate></body></replicate></worldbody><sensor>{}</sensor></mujoco>"#,
        r#"<tactile geom="gb0" mesh="m"/>"#.repeat(100)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": tactile_ncon_bomb })
        )
        .contains("safety limit")
    );
    let interp_flex_18_cell_bomb = r#"<mujoco><worldbody/><deformable><flex name="f" dim="3" dof="quadratic" cellcount="3 3 2" body="world" vertex="-1 -1 -1 20 -1 -1 -1 20 -1 -1 -1 20" element="0 1 2 3"/></deformable></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": interp_flex_18_cell_bomb })
        )
        .contains("safety limit")
    );
    let interp_flex_cut_eig_bomb = r#"<mujoco><worldbody/><deformable><flex name="f" dim="3" dof="quadratic" cellcount="2 2 2" body="world" vertex="-1 -1 -1 20 -1 -1 -1 20 -1 -1 -1 20" element="0 1 2 3"/></deformable><equality><flexstrain flex="f"/></equality></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": interp_flex_cut_eig_bomb })
        )
        .contains("safety limit")
    );

    // Compile-time `count_n_jmom` tendon depth scan, non-disjoint flex contact `jac_sum` merge,
    // articulated `<equality><flexstrain>` `cell_strain_jac`, `RK4` 4x collision passes, and
    // `discrete` PCG `flex_interp_kernel` `81 * nv` zero-fill.
    let mut jmom_tendon_depth_bomb = String::from(
        r#"<mujoco><option solver="CG" iterations="0" ccd_iterations="1"/><worldbody><site name="s0"/>"#,
    );
    for i in 0..60 {
        jmom_tendon_depth_bomb.push_str("<body>");
        if i == 0 {
            jmom_tendon_depth_bomb.push_str(r#"<joint type="hinge"/>"#);
        }
    }
    jmom_tendon_depth_bomb.push_str(r#"<site name="s1"/>"#);
    jmom_tendon_depth_bomb.push_str(&"</body>".repeat(60));
    jmom_tendon_depth_bomb.push_str(r#"</worldbody><tendon><spatial name="t0"><site site="s0"/>"#);
    jmom_tendon_depth_bomb.push_str(&r#"<site site="s1"/>"#.repeat(9_999));
    jmom_tendon_depth_bomb.push_str("</spatial></tendon><actuator>");
    jmom_tendon_depth_bomb.push_str(&r#"<motor tendon="t0"/>"#.repeat(2_000));
    jmom_tendon_depth_bomb.push_str("</actuator></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": jmom_tendon_depth_bomb })
        )
        .contains("safety limit")
    );
    let merge_branch_joints = r#"<joint type="hinge"/>"#.repeat(34);
    let flex_verts400 = "0 0 -0.1 ".repeat(400);
    let flex_con_jac_merge_bomb = format!(
        r#"<mujoco><size memory="16M"/><option integrator="Euler" solver="CG" iterations="0" ccd_iterations="1"/><worldbody><geom type="plane" size="100 100 0.1" condim="1" adhesion="1"/><body name="trunk"><joint type="hinge"/><replicate count="27"><body>{merge_branch_joints}</body></replicate></body></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="1 1 1" body="world" vertex="{}" element="0 1 2 3"/></deformable></mujoco>"#,
        flex_verts400.trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flex_con_jac_merge_bomb })
        )
        .contains("safety limit")
    );
    let flexstrain_cell_jac_bomb = format!(
        r#"<mujoco><option integrator="Euler" solver="CG" iterations="0" ccd_iterations="1"/><compiler><lengthrange mode="all" inttotal="0.3" timestep="0.01"/></compiler><worldbody><body name="b0"><joint name="j0" type="hinge"/>{}</body><replicate count="26"><body>{site_trn_joints}</body></replicate></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="1 1 1" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="0 1 2 3"/></deformable><equality>{}</equality><actuator><motor joint="j0"/></actuator></mujoco>"#,
        r#"<joint type="hinge"/>"#.repeat(29),
        r#"<flexstrain flex="f"/>"#.repeat(7)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": flexstrain_cell_jac_bomb })
        )
        .contains("safety limit")
    );
    let rk4_hfield_coll_4x_bomb = r#"<mujoco><option integrator="RK4" solver="CG" iterations="0" ccd_iterations="1"/><asset><hfield name="h" nrow="200" ncol="200" size="1 1 1 0.1"/></asset><worldbody><geom type="hfield" hfield="h"/><replicate count="24"><geom type="box" size="1 1 1"/></replicate></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": rk4_hfield_coll_4x_bomb })
        )
        .contains("safety limit")
    );
    let discrete_pcg_zero_fill_bomb = r#"<mujoco><size memory="24K"/><option integrator="discrete" solver="CG" iterations="1000" ls_iterations="0" ccd_iterations="1"/><worldbody><replicate count="485"><body><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/><joint type="hinge"/></body></replicate><replicate count="26"><body><joint type="hinge"/></body></replicate></worldbody><deformable><flex name="f" dim="3" dof="quadratic" cellcount="1 1 1" body="world" vertex="0 0 0 1 0 0 0 1 0 0 0 1" element="0 1 2 3"/></deformable></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": discrete_pcg_zero_fill_bomb })
        )
        .contains("safety limit")
    );

    // `Newton` `make_hessian` `J^T D J` at `iterations="0"`, `discrete` + `Newton` rank-1 Gram
    // assembly (`eff_lower_cap` + `eff_lower`), and `discrete` + `CG` matrix-free 2D shell bending.
    let newton_make_hessian_bomb = format!(
        r#"<mujoco><size memory="64M"/><option solver="Newton" jacobian="dense" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody><body name="b0">{fluid_chain_joints}</body></worldbody><equality>{}</equality></mujoco>"#,
        r#"<weld body1="b0" body2="world"/>"#.repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": newton_make_hessian_bomb })
        )
        .contains("safety limit")
    );
    let gram_chain_joints = r#"<joint type="hinge"/>"#.repeat(150);
    let discrete_newton_gram_bomb = format!(
        r#"<mujoco><size memory="64M"/><option integrator="discrete" solver="Newton" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody><body>{gram_chain_joints}<site name="s0"/></body><body>{gram_chain_joints}<site name="s1"/></body></worldbody><actuator>{}</actuator></mujoco>"#,
        r#"<orientation site="s0" refsite="s1" kp="100"/>"#.repeat(800)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_newton_gram_bomb })
        )
        .contains("safety limit")
    );
    let discrete_cg_shell_bend_bomb = format!(
        r#"<mujoco><size memory="16K"/><option integrator="discrete" solver="CG" iterations="1000" ls_iterations="0" ccd_iterations="1"/><worldbody><replicate count="50"><body><joint type="hinge"/></body></replicate></worldbody><deformable><flex name="f" dim="2" body="world" vertex="0 0 0 1 0 0 0 1 0" element="{}"/></deformable></mujoco>"#,
        "0 1 2 ".repeat(72).trim()
    );
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": discrete_cg_shell_bend_bomb })
        )
        .contains("safety limit")
    );

    // `discrete` passive flex `O(ncon^2)` `contact_pair_multiplicity` scan and
    // `discrete` + `CG` `eff_prec_fold_tree_blocks` quadratic Gram folding at `iterations="0"`.
    let flex_verts91 = "0 0 -100 ".repeat(91);
    let flex_bodies91 = format!("b1 b2 {}", "b1 ".repeat(89));
    let discrete_flex_con_mult_sq_bomb = format!(
        r#"<mujoco><size memory="5M"/><option integrator="discrete" solver="CG" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody><replicate count="114"><geom type="plane" size="1 1 1"/></replicate><body name="b1"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body><body name="b2"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body></worldbody><deformable><flex name="f" dim="2" body="{}" vertex="{}" element="0 1 2"><contact passive="true" condim="1"/></flex></deformable></mujoco>"#,
        flex_bodies91.trim(),
        flex_verts91.trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_flex_con_mult_sq_bomb })
        )
        .contains("safety limit")
    );
    let mut discrete_cg_fold_blocks_bomb = String::from(
        r#"<mujoco><size memory="48M"/><option integrator="discrete" solver="CG" jacobian="sparse" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody>"#,
    );
    for i in 0..150 {
        use std::fmt::Write as _;
        write!(
            discrete_cg_fold_blocks_bomb,
            r#"<body><joint name="ja{i}" type="hinge"/><joint name="jb{i}" type="hinge"/><joint name="jc{i}" type="hinge"/></body>"#
        )
        .expect("write");
    }
    discrete_cg_fold_blocks_bomb.push_str(
        r#"<body name="bf0"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body><body name="bf1"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body><body name="bf2"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body></worldbody><deformable><flex name="f" dim="2" body="bf0 bf1 bf2" vertex="0 0 0 1 0 0 0 1 0" element="0 1 2"/></deformable><tendon><fixed name="t0">"#,
    );
    for i in 0..150 {
        use std::fmt::Write as _;
        write!(
            discrete_cg_fold_blocks_bomb,
            r#"<joint joint="ja{i}" coef="1"/><joint joint="jb{i}" coef="1"/><joint joint="jc{i}" coef="1"/>"#
        )
        .expect("write");
    }
    discrete_cg_fold_blocks_bomb.push_str("</fixed></tendon><equality>");
    discrete_cg_fold_blocks_bomb.push_str(&r#"<tendon tendon1="t0"/>"#.repeat(2_000));
    discrete_cg_fold_blocks_bomb.push_str("</equality></mujoco>");
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": discrete_cg_fold_blocks_bomb })
        )
        .contains("safety limit")
    );

    // `O(nactuator^2)` `tendon_act_frc_clamped` + `sin()` under `discrete` and `implicitfast`.
    let tendon_actfrclimit_discrete_bomb = format!(
        r#"<mujoco><option integrator="discrete" solver="CG" iterations="0" ls_iterations="0" ccd_iterations="1"/><default><general tendon="t0" dyntype="none" gaintype="dcmotor" biastype="dcmotor" gainprm="1 1" biasprm="1 1 0"/></default><worldbody><body><joint name="j0" type="hinge"/></body></worldbody><tendon><fixed name="t0" actuatorfrcrange="-1e6 1e6"><joint joint="j0" coef="1"/></fixed></tendon><actuator>{}</actuator></mujoco>"#,
        "<general/>".repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": tendon_actfrclimit_discrete_bomb })
        )
        .contains("safety limit")
    );
    let tendon_actfrclimit_implicit_bomb = format!(
        r#"<mujoco><option integrator="implicitfast" solver="CG" iterations="0" ls_iterations="0" ccd_iterations="1"/><default><tendon actuatorfrclimited="true" actuatorfrcrange="-1e6 1e6"/><general tendon="t0" dyntype="none" gaintype="dcmotor" biastype="dcmotor" gainprm="1 1" biasprm="1 1 0"/></default><worldbody><body><joint name="j0" type="hinge"/></body></worldbody><tendon><fixed name="t0"><joint joint="j0" coef="1"/></fixed></tendon><actuator>{}</actuator></mujoco>"#,
        "<general/>".repeat(2_000)
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": tendon_actfrclimit_implicit_bomb })
        )
        .contains("safety limit")
    );

    // Centered `<flex>` (omitted `vertex`) must count `body` tokens and still trigger `discrete`
    // passive flex `contact_pair_multiplicity` bounds.
    let centered_bodies93 = format!("b0 b1 b2 {}", "b0 ".repeat(90));
    let centered_flex_con_mult_sq_bomb = format!(
        r#"<mujoco><size memory="16M"/><option integrator="discrete" solver="CG" iterations="0" ls_iterations="0" ccd_iterations="1"/><worldbody><replicate count="118"><geom type="plane" size="1 1 1"/></replicate><body name="b0" pos="0 0 -0.1"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body><body name="b1" pos="0.1 0 -0.1"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body><body name="b2" pos="0 0.1 -0.1"><joint type="slide"/><joint type="slide"/><joint type="slide"/></body></worldbody><deformable><flex name="f" dim="2" radius="0.01" body="{}" element="0 1 2"><contact passive="true" contype="1" conaffinity="1"/></flex></deformable></mujoco>"#,
        centered_bodies93.trim()
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": centered_flex_con_mult_sq_bomb })
        )
        .contains("safety limit")
    );

    // MultiCCD `O(npolygonmax^2)` `polygon_clip` / `aligned_faces` on high-gon mesh pairs
    // (`sim_inspect_model` single-step and `sim_step_rollout`, covering Mesh×Mesh, Mesh×Box,
    // Mesh×Hfield, and explicit `<contact><pair>`), plus `Hfield × Mesh` distance sensor guard.
    let mut ring500 = String::from("0 0 1");
    for k in 0..500_u32 {
        use std::fmt::Write as _;
        let theta = f64::from(k) * std::f64::consts::TAU / 500.0;
        write!(ring500, " {:.5} {:.5} 0", theta.cos(), theta.sin()).expect("write");
    }
    let multiccd_mesh_inspect_bomb = format!(
        r#"<mujoco><option iterations="0" ls_iterations="0" ccd_iterations="1"/><asset><mesh name="p" vertex="{ring500}"/></asset><worldbody><replicate count="5"><body><geom type="mesh" mesh="p"/></body></replicate></worldbody></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": multiccd_mesh_inspect_bomb })
        )
        .contains("compiled per-step simulation work")
    );
    let multiccd_mesh_rollout_bomb = format!(
        r#"<mujoco><option iterations="0" ls_iterations="0" ccd_iterations="1"/><asset><mesh name="p" vertex="{ring500}"/><hfield name="hf" nrow="2" ncol="2" size="1 1 1 0.1"/></asset><worldbody><geom name="ghf" type="hfield" hfield="hf"/><body><geom name="gm1" type="mesh" mesh="p"/></body><body><geom name="gb" type="box" size="1 1 1"/></body></worldbody><contact><pair geom1="gm1" geom2="gb"/><pair geom1="gm1" geom2="ghf"/></contact></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_step_rollout",
            json!({ "xml": multiccd_mesh_rollout_bomb, "n_steps": 100 })
        )
        .contains("rollout work")
    );
    let hfield_mesh_dist_sensor_bomb = format!(
        r#"<mujoco><option iterations="0" ls_iterations="0" ccd_iterations="1"/><asset><mesh name="p" vertex="{ring500}"/><hfield name="hf" nrow="4" ncol="4" size="1 1 1 0.1"/></asset><worldbody><geom name="ghf" type="hfield" hfield="hf"/><body><geom name="gm" type="mesh" mesh="p"/></body></worldbody><sensor><distance geom1="ghf" geom2="gm"/></sensor></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": hfield_mesh_dist_sensor_bomb })
        )
        .contains("safety limit")
    );

    // Compile-time SDF mesh octree depth is clamped to `4` (matching runtime `OCT_STOP_DEPTH`),
    // so two worst-case 15-sheet planar `inertia="shell"` SDF meshes compile fast in bounded RAM.
    let mut sdf_verts = String::new();
    let mut sdf_faces = String::new();
    let h_xy = 0.909_089_f64;
    let h_z = 0.909_091_f64;
    for sheet in 0..15_i32 {
        use std::fmt::Write as _;
        let x = -0.875 + f64::from(sheet) * 0.125;
        let base = sheet * 4;
        write!(
            sdf_verts,
            "{x:.6} -{h_xy:.6} -{h_z:.6} {x:.6} {h_xy:.6} -{h_z:.6} {x:.6} {h_xy:.6} {h_z:.6} {x:.6} -{h_xy:.6} {h_z:.6} "
        )
        .expect("write");
        write!(
            sdf_faces,
            "{base} {} {} {base} {} {} ",
            base + 1,
            base + 2,
            base + 2,
            base + 3
        )
        .expect("write");
    }
    sdf_verts.push_str("-0.909089 0 0 0.909089 0 0");
    sdf_faces.push_str("60 0 1 61 56 57");
    let sdf_octree_clamped = format!(
        r#"<mujoco><asset><mesh name="m0" inertia="shell" vertex="{sdf_verts}" face="{sdf_faces}"/><mesh name="m1" inertia="shell" vertex="{sdf_verts}" face="{sdf_faces}"/></asset><worldbody><geom type="sdf" mesh="m0" contype="0" conaffinity="0"/><geom type="sdf" mesh="m1" contype="0" conaffinity="0"/></worldbody></mujoco>"#
    );
    let sdf_inspected = call_tool_ok(
        &big_server,
        "sim_inspect_model",
        json!({ "xml": sdf_octree_clamped }),
    );
    assert_eq!(sdf_inspected["dimensions"]["ngeom"], 2);

    // `<mesh face="0 1 2"/>` + `<site type="mesh"/>` + non-replicated `<touch site="s"/>` must
    // price `inside_site` using `2 * V` convex-hull polygons rather than explicit face count (`1`).
    let sphere_bodies100 =
        r#"<body><joint type="slide"/><geom type="sphere" size="0.001" gap="10"/></body>"#
            .repeat(100);
    let mesh_site_touch_bomb = format!(
        r#"<mujoco><size memory="1600K"/><option solver="CG" iterations="0" jacobian="sparse"/><asset><mesh name="m" inertia="convex" vertex="{ring500}" face="0 1 2"/></asset><worldbody><site name="s" type="mesh" mesh="m"/>{sphere_bodies100}</worldbody><sensor><touch site="s"/></sensor></mujoco>"#
    );
    assert!(
        call_tool_err(
            &big_server,
            "sim_inspect_model",
            json!({ "xml": mesh_site_touch_bomb })
        )
        .contains("safety limit")
    );

    // `<option><flag sleep="enable"/>` is disabled so `compile_spec` cannot run unguarded
    // `asleep_init` collision `forward()` passes prior to compiled MultiCCD budgets.
    let sleep_flag_bomb = r#"<mujoco><option><flag sleep="enable"/></option><worldbody><body sleep="init"><joint type="slide"/><geom type="sphere" size="0.1"/></body></worldbody></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sleep_flag_bomb })
        )
        .contains("disabled in sandboxed MCP mode")
    );

    // Camera `<rangefinder>` against an SDF geom must price 40-step `ray_sdf` octree raymarching
    // (`320` geom-ops / ray) in `<lengthrange>` and `sim_step_rollout` regardless of `face` count.
    let sdf_rangefinder_lr_bomb = r#"<mujoco><compiler><lengthrange mode="all" inttotal="8.64" timestep="0.01"/></compiler><asset><mesh name="m" vertex="0 0 0 100 0 0 0 100 0 0 0 100" face="0 1 2" inertia="convex"/></asset><worldbody><geom type="sdf" mesh="m"/><camera name="c" resolution="68 68" fovy="0.01" pos="1 1 0.0001"/><body name="b"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><joint name="j" type="hinge"/></body></worldbody><actuator><motor joint="j"/></actuator><sensor><rangefinder camera="c"/></sensor></mujoco>"#;
    assert!(
        call_tool_err(
            &server,
            "sim_inspect_model",
            json!({ "xml": sdf_rangefinder_lr_bomb })
        )
        .contains("safety limit")
    );
    let err_rep_geoms = call_tool_err(
        &server,
        "sim_inspect_model",
        json!({ "xml": replicated_geoms }),
    );
    assert!(
        err_rep_geoms.contains("safety limit"),
        "expected replicate geom guard, got: {err_rep_geoms}"
    );
    let huge_inline = format!(
        "<mujoco><worldbody><!-- {} --></worldbody></mujoco>",
        "a".repeat(5000)
    );
    let err_inline_big = call_tool_err(&server, "sim_inspect_model", json!({ "xml": huge_inline }));
    assert!(
        err_inline_big.contains("exceeds maximum"),
        "got: {err_inline_big}"
    );

    // Legitimate small texture, sentinel cellcount, and bounded size attrs remain allowed.
    let ok_bounded_xml = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": r#"<mujoco><size nkey="2" nuser_body="2"/><asset><texture name="chk" type="2d" builtin="checker" width="64" height="64"/></asset><worldbody><body name="b"><geom type="sphere" size="0.1"/></body></worldbody></mujoco>"#
        }),
    );
    assert_eq!(ok_bounded_xml["dimensions"]["nbody"], 2);

    // Spatial-hash overflow guard in mesh_repair & extreme-coord shell guard.
    fs::write(
        ws.path().join("tri.obj"),
        "v 0 0 0\nv 10 0 0\nv 0 10 0\nf 1 2 3\n",
    )
    .expect("write tri");
    let err_weld_tiny = call_tool_err(
        &server,
        "mesh_repair",
        json!({ "input_path": "tri.obj", "output_path": "never_created/r.obj", "weld_epsilon": 1e-300 }),
    );
    assert!(err_weld_tiny.contains("too small"), "got: {err_weld_tiny}");
    // Invalid call must not create nested parent directory before validation completes.
    assert!(!ws.path().join("never_created").exists());

    fs::write(
        ws.path().join("extreme.obj"),
        "v 1e308 0 0\nv 0 10 0\nv 0 0 10\nf 1 2 3\n",
    )
    .expect("write extreme");
    let err_shell_ovf = call_tool_err(
        &server,
        "mesh_shell",
        json!({
            "input_path": "extreme.obj",
            "output_path": "never_created2/s.stl",
            "wall_thickness": 1.0,
            "offset": 5e307,
            "voxel_size": 1e307,
            "method": "fast"
        }),
    );
    assert!(
        err_shell_ovf.contains("safety") || err_shell_ovf.contains("overflowed"),
        "got: {err_shell_ovf}"
    );
    assert!(!ws.path().join("never_created2").exists());

    // Flat sheet 325x325x0 with offset=1.0, voxel_size=0.5 accounts for 10*voxel_size padding.
    fs::write(
        ws.path().join("sheet.obj"),
        "v 0 0 0\nv 325 0 0\nv 325 325 0\nv 0 325 0\nf 1 2 3\nf 1 3 4\n",
    )
    .expect("write sheet");
    let err_sheet = call_tool_err(
        &server,
        "mesh_shell",
        json!({
            "input_path": "sheet.obj",
            "output_path": "sheet_out.stl",
            "wall_thickness": 2.0,
            "offset": 1.0,
            "voxel_size": 0.5,
            "method": "fast"
        }),
    );
    assert!(err_sheet.contains("safety limit"), "got: {err_sheet}");

    // Host existence oracle eliminated & root path not disclosed.
    let err_existing = call_tool_err(&server, "mesh_inspect", json!({ "path": "/etc/hosts" }));
    let err_missing = call_tool_err(
        &server,
        "mesh_inspect",
        json!({ "path": "/etc/definitely_nonexistent_cf_mcp_probe" }),
    );
    assert!(err_existing.contains("escapes workspace root"));
    assert!(err_missing.contains("escapes workspace root"));
    assert!(!err_existing.contains(&ws.path().display().to_string()));

    // Disjoint intersect & tighter infill voxel budget.
    let err_disjoint = call_tool_err(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "intersect",
                "a": { "op": "sphere", "radius": 1.0 },
                "b": { "op": "translate", "offset": [10.0, 0.0, 0.0], "child": { "op": "sphere", "radius": 1.0 } }
            },
            "tolerance": 1.0
        }),
    );
    assert!(
        err_disjoint.contains("empty bounding box"),
        "got: {err_disjoint}"
    );

    let err_infill_budget = call_tool_err(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": {
                "op": "infill",
                "kind": "gyroid",
                "scale": 1.0,
                "lattice_thickness": 0.5,
                "wall_thickness": 1.0,
                "child": { "op": "cuboid", "half_extents": [50.0, 50.0, 50.0] }
            },
            "tolerance": 1.0
        }),
    );
    assert!(
        err_infill_budget.contains("safety limit"),
        "got: {err_infill_budget}"
    );

    // Extended XML LFI regression matrix + BOM + `<light dir="..."/>` allowed.
    let lfi_xmls = [
        r#"<mujoco><asset><model name="m" file="/etc/passwd"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><texture name="t" fileleft="/etc/passwd"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><hfield name="h" file="/etc/passwd"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><asset><skin name="s" file="/etc/passwd"/></asset><worldbody/></mujoco>"#,
        r#"<mujoco><worldbody><flexcomp name="f" file="/etc/passwd"/></worldbody></mujoco>"#,
        r#"<mujoco><INCLUDE file="/etc/passwd"/><worldbody/></mujoco>"#,
        r#"<mujoco><ns:include file="/etc/passwd"/><worldbody/></mujoco>"#,
        "\u{feff}<mujoco><include file=\"/etc/passwd\"/><worldbody/></mujoco>",
    ];
    for xml in lfi_xmls {
        let err = call_tool_err(&server, "sim_inspect_model", json!({ "xml": xml }));
        assert!(
            err.contains("disabled in sandboxed MCP mode"),
            "expected LFI block for `{xml}`, got: {err}"
        );
    }
    let ok_light = call_tool_ok(
        &server,
        "sim_inspect_model",
        json!({
            "xml": "\u{feff}<mujoco><worldbody><light dir=\"0 0 -1\"/><body name=\"b\"><geom type=\"sphere\" size=\"0.1\"/></body></worldbody></mujoco>"
        }),
    );
    assert_eq!(ok_light["dimensions"]["nbody"], 2);

    // Rollout reports `diverged` and `samples_truncated`.
    let rollout_ok = call_tool_ok(
        &server,
        "sim_step_rollout",
        json!({
            "xml": r#"<mujoco><worldbody><body name="b"><joint type="hinge"/><geom type="sphere" size="0.1"/></body></worldbody></mujoco>"#,
            "n_steps": 5,
            "sample_every": 1
        }),
    );
    assert_eq!(rollout_ok["diverged"], false);
    assert_eq!(rollout_ok["samples_truncated"], false);

    // CRLF exact max_line_bytes (1024 payload + \r\n) accepted cleanly in serve_io.
    let prefix = r#"{"jsonrpc":"2.0","id":""#;
    let suffix = r#"","method":"ping"}"#;
    let pad_len = 1024 - prefix.len() - suffix.len();
    let exact_crlf = format!("{prefix}{}{suffix}\r\n", "a".repeat(pad_len));
    assert_eq!(exact_crlf.len(), 1026);
    let mut crlf_out = Vec::new();
    server
        .serve_io(Cursor::new(exact_crlf.as_bytes()), &mut crlf_out)
        .expect("serve_io crlf");
    let crlf_resp: Value =
        serde_json::from_str(String::from_utf8(crlf_out).expect("utf8").trim()).expect("json");
    assert!(
        crlf_resp["error"].is_null(),
        "CRLF exact limit failed: {crlf_resp}"
    );

    // Range-checked optional params validated even when toggle flags are false.
    assert!(
        call_tool_err(
            &server,
            "mesh_repair",
            json!({ "input_path": "tri.obj", "output_path": "out_r.obj", "fill_holes": false, "max_hole_edges": 2 })
        )
        .contains("max_hole_edges")
    );
    assert!(
        call_tool_err(
            &server,
            "mesh_printability",
            json!({ "path": "tri.obj", "suggest_orientation": false, "orientation_samples": 0 })
        )
        .contains("orientation_samples")
    );

    // `output_path` is workspace-relative (not canonical host path).
    let rel_check = call_tool_ok(
        &server,
        "design_solid_to_mesh",
        json!({
            "solid": { "op": "sphere", "radius": 3.0 },
            "tolerance": 1.5,
            "output_path": "rel/sphere.stl"
        }),
    );
    assert_eq!(rel_check["output_path"], "rel/sphere.stl");

    // Extreme 1e200 coordinates skip OBB cleanly without NaN.
    fs::write(
        ws.path().join("huge_coord.obj"),
        "v 1e200 0 0\nv 0 1e200 0\nv 0 0 1e200\nf 1 2 3\n",
    )
    .expect("write huge_coord");
    let huge_insp = call_tool_ok(&server, "mesh_inspect", json!({ "path": "huge_coord.obj" }));
    assert!(huge_insp["obb"].is_null());
    assert_eq!(huge_insp["is_empty"], false);

    // `soft_tet_mesh_inspect` rejects > 64 field channels.
    let mut too_many_fields = serde_json::Map::new();
    for k in 0..65 {
        too_many_fields.insert(
            format!("f_{k}"),
            json!({ "location": "cell", "scalars": [1.0] }),
        );
    }
    let err_many_fields = call_tool_err(
        &server,
        "soft_tet_mesh_inspect",
        json!({
            "tet_mesh": {
                "vertices": [[0.0,0.0,0.0],[1.0,0.0,0.0],[0.0,1.0,0.0],[0.0,0.0,1.0]],
                "tets": [[0,1,2,3]]
            },
            "fields": Value::Object(too_many_fields)
        }),
    );
    assert!(
        err_many_fields.contains("safety limit"),
        "got: {err_many_fields}"
    );
}
