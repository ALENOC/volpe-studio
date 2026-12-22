//! `volpe-mcp`: MCP server on stdio for the Volpe Studio workspace.
//!
//! Newline-delimited JSON-RPC 2.0: one request per line on stdin, one response per line
//! on stdout, logs on stderr. Synchronous: a tool call blocks the loop until it finishes.

mod tools;

use std::io::{self, BufRead, Write};

use serde_json::{json, Value};
use tools::ToolError;

/// Protocol versions accepted in `initialize`.
const VERSIONS: [&str; 3] = ["2024-11-05", "2025-03-26", "2025-06-18"];

const INSTRUCTIONS: &str = "Control Volpe Studio, the native Linux software for the 3DMakerpro Fox 3D scanner. \
Start with check_scan, which tells how good a scan is and what to do next: repair_scan undoes an \
object recorded twice and combines scans, complete_scan fills missing areas, clean_scan removes the \
background, process_mesh builds a closed surface (poisson, detail 160 or more), view_model shows the \
result: look at it before calling it done. Existing files are never replaced. probe and capture need \
the scanner connected; the other tools work on files. Lengths are millimetres, times are milliseconds.";

fn rpc_error(code: i32, message: String) -> Value {
    json!({"code": code, "message": message})
}

fn initialize(params: &Value) -> Value {
    let requested = params.get("protocolVersion").and_then(Value::as_str).unwrap_or("");
    let version = if VERSIONS.contains(&requested) { requested } else { VERSIONS[2] };
    json!({
        "protocolVersion": version,
        "capabilities": {"tools": {}},
        "serverInfo": {"name": "volpe-mcp", "version": env!("CARGO_PKG_VERSION")},
        "instructions": INSTRUCTIONS,
    })
}

fn call_tool(params: &Value) -> Result<Value, Value> {
    let name = params.get("name").and_then(Value::as_str).ok_or_else(|| rpc_error(-32602, "missing tool name".into()))?;
    let args = match params.get("arguments") {
        None | Some(Value::Null) => json!({}),
        Some(v) if v.is_object() => v.clone(),
        Some(_) => return Err(rpc_error(-32602, "tool arguments must be an object".into())),
    };
    // Long tasks tell the client that they are alive, when it asked for it.
    let token = params.get("_meta").and_then(|m| m.get("progressToken")).cloned();
    let progress = |share: f32| {
        if let Some(token) = &token {
            let note = json!({"jsonrpc": "2.0", "method": "notifications/progress",
                "params": {"progressToken": token, "progress": (share * 100.0).round(), "total": 100}});
            let mut out = io::stdout().lock();
            let _ = writeln!(out, "{note}").and_then(|()| out.flush());
        }
    };
    match tools::call(name, &args, &progress) {
        Ok(mut v) if v.get(tools::PICTURE).is_some() => {
            let data = v.as_object_mut().and_then(|o| o.remove(tools::PICTURE)).unwrap_or_default();
            Ok(json!({"content": [{"type": "image", "data": data, "mimeType": "image/png"}, {"type": "text", "text": v.to_string()}], "isError": false}))
        }
        Ok(v) => Ok(json!({"content": [{"type": "text", "text": v.to_string()}], "isError": false})),
        Err(ToolError::Unknown(m) | ToolError::Invalid(m)) => Err(rpc_error(-32602, m)),
        Err(ToolError::Failed(m)) => Ok(json!({"content": [{"type": "text", "text": m}], "isError": true})),
    }
}

/// Handles one JSON-RPC 2.0 message; returns `None` for notifications.
fn handle(msg: &Value) -> Option<Value> {
    if !msg.is_object() {
        return Some(json!({"jsonrpc": "2.0", "id": Value::Null, "error": rpc_error(-32600, "request must be an object".into())}));
    }
    let Some(id) = msg.get("id").cloned() else {
        // Notification (no "id" field): never emit a response.
        return None;
    };
    if msg.get("jsonrpc").and_then(Value::as_str) != Some("2.0") {
        return Some(json!({"jsonrpc": "2.0", "id": id, "error": rpc_error(-32600, "jsonrpc must be \"2.0\"".into())}));
    }
    let Some(method) = msg.get("method").and_then(Value::as_str) else {
        return Some(json!({"jsonrpc": "2.0", "id": id, "error": rpc_error(-32600, "missing method".into())}));
    };
    let params = match msg.get("params") {
        None | Some(Value::Null) => json!({}),
        Some(v) if v.is_object() => v.clone(),
        Some(_) => {
            return Some(json!({"jsonrpc": "2.0", "id": id, "error": rpc_error(-32602, "params must be an object".into())}));
        }
    };
    let result = match method {
        "initialize" => Ok(initialize(&params)),
        "ping" => Ok(json!({})),
        "tools/list" => Ok(json!({"tools": tools::list()})),
        "tools/call" => call_tool(&params),
        other => Err(rpc_error(-32601, format!("unknown method {other}"))),
    };
    Some(match result {
        Ok(v) => json!({"jsonrpc": "2.0", "id": id, "result": v}),
        Err(e) => json!({"jsonrpc": "2.0", "id": id, "error": e}),
    })
}

fn main() -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    for line in stdin.lock().lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let resp = match serde_json::from_str::<Value>(&line) {
            Ok(msg) => handle(&msg),
            Err(e) => Some(json!({"jsonrpc": "2.0", "id": Value::Null, "error": rpc_error(-32700, format!("parse error: {e}"))})),
        };
        if let Some(resp) = resp {
            writeln!(out, "{resp}")?;
            out.flush()?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(method: &str, params: Value) -> Value {
        json!({"jsonrpc": "2.0", "id": 1, "method": method, "params": params})
    }

    #[test]
    fn initialize_negotiates_version() {
        let r = handle(&request("initialize", json!({"protocolVersion": "2024-11-05"}))).unwrap();
        assert_eq!(r["result"]["protocolVersion"], "2024-11-05");
        assert_eq!(r["result"]["serverInfo"]["name"], "volpe-mcp");
        assert!(r["result"]["capabilities"]["tools"].is_object());
        let r = handle(&request("initialize", json!({"protocolVersion": "1999-01-01"}))).unwrap();
        assert_eq!(r["result"]["protocolVersion"], "2025-06-18");
    }

    #[test]
    fn notifications_get_no_response() {
        assert!(handle(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"})).is_none());
        assert!(handle(&json!({"jsonrpc": "2.0", "method": "notifications/cancelled", "params": {}})).is_none());
    }

    #[test]
    fn ping_list_and_unknown_method() {
        let r = handle(&request("ping", json!({}))).unwrap();
        assert_eq!(r["result"], json!({}));
        let r = handle(&request("tools/list", json!({}))).unwrap();
        assert_eq!(r["result"]["tools"].as_array().unwrap().len(), 18);
        let r = handle(&request("resources/list", json!({}))).unwrap();
        assert_eq!(r["error"]["code"], -32601);
    }

    #[test]
    fn tool_call_roundtrip_and_errors() {
        let dir = std::env::temp_dir().join(format!("volpe-mcp-call-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let src = dir.join("in.ply");
        let m = volpe_io::Mesh { positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], faces: vec![[0, 1, 2]], ..Default::default() };
        volpe_cli::write_mesh(&src, &m).unwrap();
        let dst = dir.join("out.stl");
        let r = handle(&request("tools/call", json!({"name": "convert", "arguments": {"input": src.display().to_string(), "output": dst.display().to_string()}}))).unwrap();
        assert_eq!(r["result"]["isError"], false);
        let payload: Value = serde_json::from_str(r["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        assert_eq!(payload["vertices"], 3);
        assert_eq!(payload["faces"], 1);
        assert!(dst.exists());
        // unknown tool: protocol error
        let r = handle(&request("tools/call", json!({"name": "nope"}))).unwrap();
        assert_eq!(r["error"]["code"], -32602);
        // execution failure: isError result
        let r = handle(&request("tools/call", json!({"name": "mesh_info", "arguments": {"input": "/nonexistent.ply"}}))).unwrap();
        assert_eq!(r["result"]["isError"], true);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn malformed_messages() {
        let r = handle(&json!([1, 2])).unwrap();
        assert_eq!(r["error"]["code"], -32600);
        assert_eq!(r["id"], Value::Null);
        let r = handle(&json!({"jsonrpc": "2.0", "id": 1})).unwrap();
        assert_eq!(r["error"]["code"], -32600);
        assert_eq!(r["id"], 1);
        let r = handle(&json!({"jsonrpc": "1.0", "id": 2, "method": "ping"})).unwrap();
        assert_eq!(r["error"]["code"], -32600);
        let r = handle(&json!({"jsonrpc": "2.0", "id": 3, "method": "ping", "params": [1]})).unwrap();
        assert_eq!(r["error"]["code"], -32602);
    }
}
