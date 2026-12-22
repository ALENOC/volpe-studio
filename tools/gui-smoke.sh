#!/bin/bash
# Smoke test: start volpe-gui on a private Xvfb display; it closes itself after
# about 30 frames when VOLPE_GUI_SMOKE is set. Exit 0 means the GUI rendered.
# usage: tools/gui-smoke.sh [path-to-volpe-gui]
set -euo pipefail
D=$(cd "$(dirname "$0")/.." && pwd)
BIN=${1:-$D/volpe/target/release/volpe-gui}
if [ ! -x "$BIN" ]; then
  echo "missing binary: $BIN (build it with cargo build --release)" >&2
  exit 1
fi
if [ -e /tmp/.X11-unix/X77 ]; then
  echo "display :77 already in use" >&2
  exit 1
fi
Xvfb :77 -screen 0 1280x800x24 -ac -nolisten tcp >/dev/null 2>&1 &
XP=$!
trap 'kill $XP 2>/dev/null || true; wait $XP 2>/dev/null || true' EXIT
sleep 2
# Unset WAYLAND_DISPLAY so the window opens on Xvfb, not on the desktop session.
env -u WAYLAND_DISPLAY DISPLAY=:77 LIBGL_ALWAYS_SOFTWARE=1 VOLPE_GUI_SMOKE=1 "$BIN"
echo "gui smoke: ok"
