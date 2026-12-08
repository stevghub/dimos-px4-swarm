#!/usr/bin/env bash
# One QGroundControl for the whole swarm.
#
# Nothing has to be configured for it to show all three aircraft. Every PX4
# instance sends its ground-station link to UDP 14550 on this machine, QGC
# listens on 14550 by default, and each drone has its own MAVLink system ID
# (1, 2, 3). QGC shows a vehicle selector at the top ("Vehicle 1/2/3") and
# draws all of them on the map.
#
# Downloads the QGroundControl AppImage on first run.
set -euo pipefail

APP="${QGC_APP:-$HOME/QGroundControl-x86_64.AppImage}"
URL="${QGC_URL:-https://d176tv9ibo4jno.cloudfront.net/builds/master/QGroundControl-x86_64.AppImage}"

if [ ! -f "$APP" ]; then
  echo "[qgc] downloading QGroundControl to $APP ..."
  wget -O "$APP" "$URL"
  chmod +x "$APP"
fi

# Runtime libraries the AppImage needs; skipped if already present.
if ! dpkg -s libfuse2 >/dev/null 2>&1; then
  echo "[qgc] installing runtime libraries (sudo) ..."
  sudo apt-get update -qq || true
  sudo apt-get install -y libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0 || true
fi

echo "[qgc] launching. It connects to every simulated drone on UDP 14550 by itself."
# FUSE is unreliable under WSL; fall back to unpacking the AppImage.
"$APP" "$@" || "$APP" --appimage-extract-and-run "$@"
