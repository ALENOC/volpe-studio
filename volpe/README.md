# Volpe Studio (Rust workspace)

Native Linux software, in Rust, for the 3DMakerpro **Fox** 3D scanner.

## Crates

| Crate | Status | Content |
|---|---|---|
| `volpe-core` | working, tested | Device types and serial rules, brightness levels, Sonix flash protocol, calibration store, one-axis and two-axis turntable/accessory protocols, LAN transfer framing, i18n, settings |
| `volpe-uvc` | working, verified on the scanner | sysfs discovery by VID/PID, UVC extension unit queries, serial number read (flash, USB serial fallback) |
| `volpe-io` | working, tested | PLY (ASCII and binary), STL, OBJ with MTL, ASC/XYZ, JSON, PNG/JPEG/Netpbm, zip and 7z archive reading |
| `volpe-oneshot` | working, verified on Fox captures | calibration reader, undistortion, coded stripe recognition (Fast/Fine) and calibrated single-frame depth |
| `volpe-tsdf` | working, tested | TSDF fusion of depth maps, marching-cubes mesh extraction |
| `volpe-device` | working, verified on the scanner | Fox capture (two UVC cameras, live brightness control, MJPEG decoding, rotation, image pairs) and turntable transports: Linux USB serial and Bluetooth LE (through BlueZ on D-Bus) |
| `volpe-cli` | working, tested | Shared operations library and `volpe` binary (`probe`, `capture`, `decode`, `scan`, `reconstruct`, `texture`, `convert`, `fuse`, `info`, `process`, `check`, `clean`, `repair`, `complete`, `align`, `measure`, `calib`, `turntable`, `receive`) |
| `volpe-mcp` | working, tested | Strict JSON-RPC 2.0 MCP server on stdio: 18 tools over the same operations, limited by the settings of the GUI |
| `volpe-gui` | working, smoke-tested on Xvfb | egui/eframe (glow) GUI: Handheld, Turntable and Edit modes, tool rail with selection, line cut, move and measure tools, Process, Align and Orient panels, object list, project handling with unsaved-change checks, scan frame editor, texture from photos, seven languages, dark and light themes |

Turntable and ring-light control over USB serial and Bluetooth LE is implemented but not yet verified on hardware. Cloud account services are intentionally omitted.

Interface text is written in the code in English and Italian; the other languages are tables in
`crates/volpe-gui/src/lang/`, keyed by the English wording.

## Build and test

Requires Rust stable (edition 2021) and ImageMagick (`magick`): the `volpe-gui` build
script renders the window icon from `crates/volpe-gui/assets/volpe.svg`.

```bash
cargo test --workspace
RUSTFLAGS=-Dwarnings cargo build --workspace --all-targets --target-dir target/strict
```

GUI smoke test (private Xvfb display, software GL, self-closing):

```bash
bash ../tools/gui-smoke.sh
```

## Device access

With the Fox connected:

```bash
cargo run --release --bin volpe -- probe
```

It prints both cameras (0c45:636a and 0c45:636b) and the serial number read from the
flash of camera A. Reading the flash uses a UVC extension unit query, which needs read
and write access to the `/dev/videoN` node (membership of the `video` group is normally
enough). When the flash is blank or cannot be read, the USB serial string from sysfs is
used instead.
