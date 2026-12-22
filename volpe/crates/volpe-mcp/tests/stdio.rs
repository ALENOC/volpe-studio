//! Full stdio dialogue with the spawned `volpe-mcp` binary.

use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};

use serde_json::{json, Value};

#[test]
fn stdio_session() {
    let dir = std::env::temp_dir().join(format!("volpe-mcp-stdio-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let ply = dir.join("m.ply");
    let m = volpe_io::Mesh { positions: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]], faces: vec![[0, 1, 2]], ..Default::default() };
    volpe_cli::write_mesh(&ply, &m).unwrap();

    let mut child = Command::new(env!("CARGO_BIN_EXE_volpe-mcp"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut input = child.stdin.take().unwrap();
    let mut output = BufReader::new(child.stdout.take().unwrap());

    fn exchange(input: &mut impl Write, output: &mut impl BufRead, msg: Value) -> Value {
        writeln!(input, "{msg}").unwrap();
        input.flush().unwrap();
        let mut line = String::new();
        output.read_line(&mut line).unwrap();
        serde_json::from_str(&line).unwrap()
    }

    let r = exchange(&mut input, &mut output, json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "test", "version": "0"}}}));
    assert_eq!(r["id"], 1);
    assert_eq!(r["result"]["protocolVersion"], "2025-06-18");

    // notification: no response expected, the next reply must be for id 2
    writeln!(input, "{}", json!({"jsonrpc": "2.0", "method": "notifications/initialized"})).unwrap();
    let r = exchange(&mut input, &mut output, json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list"}));
    assert_eq!(r["id"], 2);
    assert_eq!(r["result"]["tools"].as_array().unwrap().len(), 13);

    let r = exchange(&mut input, &mut output, json!({"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "mesh_info", "arguments": {"input": ply.display().to_string()}}}));
    assert_eq!(r["id"], 3);
    assert_eq!(r["result"]["isError"], false);
    let payload: Value = serde_json::from_str(r["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(payload["vertices"], 3);
    assert_eq!(payload["faces"], 1);

    let r = exchange(&mut input, &mut output, json!({"jsonrpc": "2.0", "id": 4, "method": "ping"}));
    assert_eq!(r["result"], json!({}));

    drop(input); // EOF: the server must exit cleanly
    assert!(child.wait().unwrap().success());
    std::fs::remove_dir_all(&dir).unwrap();
}
