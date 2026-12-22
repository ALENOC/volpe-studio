//! Renders the Volpe Studio fox icon to the sizes needed at compile time.
//! Requires ImageMagick (`magick`) on PATH.

use std::path::Path;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=assets/volpe.svg");
    let out = std::env::var("OUT_DIR").expect("OUT_DIR");
    let svg = Path::new("assets/volpe.svg");
    let png = format!("{out}/volpe-128.png");
    let rgba = format!("{out}/volpe-128.rgba");
    let ok = Command::new("magick")
        .args(["-background", "none"])
        .arg(svg)
        .args(["-resize", "128x128", &png])
        .status()
        .expect("ImageMagick (magick) is required to build volpe-gui");
    assert!(ok.success(), "magick failed to render assets/volpe.svg");
    let ok = Command::new("magick")
        .arg(&png)
        .args(["-depth", "8"])
        .arg(format!("rgba:{rgba}"))
        .status()
        .expect("magick");
    assert!(ok.success(), "magick failed to export raw RGBA");
}
