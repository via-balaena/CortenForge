//! Headless `cf-mcp` stdio server CLI binary.
//!
//! Speaks newline-delimited JSON-RPC 2.0 (MCP) on `stdin` / `stdout`; all
//! diagnostic messages go exclusively to `stderr`.

#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use std::process::ExitCode;

use cf_mcp::{CliAction, cli_usage, parse_cli_args, run_stdio};

fn main() -> ExitCode {
    match parse_cli_args(std::env::args()) {
        Ok(CliAction::Help) => {
            eprintln!("{}", cli_usage());
            ExitCode::SUCCESS
        }
        Ok(CliAction::Version) => {
            eprintln!("cf-mcp {}", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        Ok(CliAction::Serve(cfg)) => match run_stdio(cfg) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("cf-mcp I/O error: {err}");
                ExitCode::FAILURE
            }
        },
        Err(msg) => {
            eprintln!("cf-mcp error: {msg}");
            ExitCode::from(2)
        }
    }
}
