#!/bin/bash
# Build the Volpe Studio .deb package with dpkg-deb (no cargo-deb).
# Requires: cargo (offline cache complete), ImageMagick (magick), dpkg-deb, objdump, gzip.
# Output: dist/volpe_<version>_amd64.deb
set -euo pipefail
D=$(cd "$(dirname "$0")/.." && pwd)
cd "$D/volpe"

VERSION=$(sed -n 's/^version = "\([^"]*\)"/\1/p' Cargo.toml | head -1)
[ -n "$VERSION" ] || { echo "cannot read workspace version" >&2; exit 1; }
# Debian sorts 0.5.0~beta.1 before 0.5.0.
VERSION=${VERSION/-/\~}

echo "== release build =="
# Keep the paths of the build machine out of the binaries.
CARGO_HOME=${CARGO_HOME:-$HOME/.cargo}
export RUSTFLAGS="--remap-path-prefix=$CARGO_HOME=/cargo --remap-path-prefix=$D=/volpe-studio ${RUSTFLAGS:-}"
cargo build --offline --release --workspace

STAGE=$(mktemp -d)
chmod 755 "$STAGE"
umask 022
trap 'rm -rf "$STAGE"' EXIT

echo "== staging =="
for b in volpe volpe-mcp volpe-gui; do
  install -Dm755 "target/release/$b" "$STAGE/usr/bin/$b"
done

SVG=crates/volpe-gui/assets/volpe.svg
for s in 48 128 256; do
  install -d "$STAGE/usr/share/icons/hicolor/${s}x${s}/apps"
  magick -background none "$SVG" -resize "${s}x${s}" "$STAGE/usr/share/icons/hicolor/${s}x${s}/apps/volpe.png"
done
install -Dm644 "$SVG" "$STAGE/usr/share/icons/hicolor/scalable/apps/volpe.svg"

install -d "$STAGE/usr/share/applications"
cat > "$STAGE/usr/share/applications/volpe.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=Volpe Studio
Comment=3D scanner workflow for the Fox device
Exec=volpe-gui
Icon=volpe
Terminal=false
Categories=Graphics;3DGraphics;
StartupWMClass=volpe-gui
EOF

install -d "$STAGE/usr/share/doc/volpe"
install -Dm644 crates/volpe-gui/assets/fonts/LICENSE-SourceSans3.txt "$STAGE/usr/share/doc/volpe/LICENSE-SourceSans3.txt"
gzip -9nc "$D/THIRD-PARTY-LICENSES.txt" > "$STAGE/usr/share/doc/volpe/THIRD-PARTY-LICENSES.txt.gz"
cat > "$STAGE/usr/share/doc/volpe/copyright" <<'EOF'
Format: https://www.debian.org/doc/packaging-manuals/copyright-format/1.0/
Upstream-Name: Volpe Studio
Source: https://github.com/ALENOC/volpe-studio

Files: *
Copyright: 2026 ALENOC
License: GPL-3+
 This program is free software: you can redistribute it and/or modify it under
 the terms of the GNU General Public License as published by the Free Software
 Foundation, either version 3 of the License, or (at your option) any later
 version.
 .
 This program is distributed in the hope that it will be useful, but WITHOUT ANY
 WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A
 PARTICULAR PURPOSE. See the GNU General Public License for more details.
 .
 On Debian systems the full text is in /usr/share/common-licenses/GPL-3. The
 libraries in the binaries are listed in THIRD-PARTY-LICENSES.txt.
EOF
printf 'volpe (%s) unstable; urgency=medium\n\n  * GUI, CLI and MCP server for the Fox scanner.\n\n -- ALENOC <185200505+ALENOC@users.noreply.github.com>  %s\n' \
  "$VERSION" "$(date -R)" | gzip -9n > "$STAGE/usr/share/doc/volpe/changelog.gz"

# The system library the programs need: build on an old system to support more.
GLIBC=$(objdump -T "$STAGE"/usr/bin/* | grep -oE 'GLIBC_[0-9.]+' | sort -Vu | tail -1)
SIZE=$(du -sk --exclude=DEBIAN "$STAGE" | cut -f1)
install -d "$STAGE/DEBIAN"
cat > "$STAGE/DEBIAN/control" <<EOF
Package: volpe
Version: $VERSION
Architecture: amd64
Maintainer: ALENOC <185200505+ALENOC@users.noreply.github.com>
Installed-Size: $SIZE
Depends: libc6 (>= ${GLIBC#GLIBC_}), libgcc-s1, libgl1, libegl1, libx11-6, libxcb1, libxkbcommon0, libxkbcommon-x11-0, libwayland-client0, libwayland-cursor0, libwayland-egl1, libxcursor1, libxrandr2, libxi6
Suggests: zenity | kdialog, bluez, fonts-noto-cjk
Section: graphics
Priority: optional
Description: 3D scanner workflow for the Fox device
 Volpe Studio drives the Fox structured-light scanner: device probe, image capture,
 TSDF and sparse fusion, frame editing, 3D mesh processing, alignment, measurement,
 photo texture, project import, LAN transfer, offline calibration storage, USB and
 Bluetooth turntable control and mesh export.
EOF

mkdir -p "$D/dist"
OUT="$D/dist/volpe_${VERSION}_amd64.deb"
dpkg-deb --build --root-owner-group "$STAGE" "$OUT"
echo "== done: $OUT =="
dpkg-deb -I "$OUT"
