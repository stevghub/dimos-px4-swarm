#!/usr/bin/env bash
# One QGroundControl for the whole swarm.
#
# Nothing has to be configured for it to show all three aircraft. Every PX4
# instance sends its ground-station link to UDP 14550 on this machine, QGC
# listens on 14550 by default, and each drone has its own MAVLink system ID
# (1, 2, 3). QGC shows a vehicle selector at the top ("Vehicle 1/2/3") and
# draws all of them on the map.
#
# Uses a QGroundControl AppImage you already have (in your home folder, Downloads
# or Desktop, or wherever QGC_APP points). If there is none it downloads one, but
# only on Ubuntu 24.04 or newer: QGroundControl's current builds do not run on
# 22.04. There, download version 5.0.8 yourself (the script says how).
set -euo pipefail

NAME="QGroundControl-x86_64.AppImage"
URL="${QGC_URL:-https://d176tv9ibo4jno.cloudfront.net/latest/$NAME}"

APP="${QGC_APP:-}"
if [ -z "$APP" ]; then
  for candidate in "$HOME/$NAME" "$HOME/Downloads/$NAME" "$HOME/Desktop/$NAME"; do
    if [ -f "$candidate" ]; then APP="$candidate"; break; fi
  done
fi

if [ -z "$APP" ]; then
  APP="$HOME/$NAME"
  version="$(. /etc/os-release 2>/dev/null && echo "${VERSION_ID:-0}")"
  if dpkg --compare-versions "$version" lt 24.04; then
    echo "[qgc] No $NAME found, and this is Ubuntu $version." >&2
    echo "      QGroundControl's current builds need Ubuntu 24.04 or newer. For 22.04:" >&2
    echo "        1. open https://github.com/mavlink/qgroundcontrol/releases/ and find v5.0.8" >&2
    echo "        2. under Assets, download $NAME into ~/Downloads" >&2
    echo "        3. run this script again" >&2
    exit 1
  fi
  echo "[qgc] downloading QGroundControl to $APP ..."
  wget -O "$APP" "$URL"
fi
[ -x "$APP" ] || chmod +x "$APP"
echo "[qgc] using $APP"

# Runtime libraries the AppImage needs; skipped if already present. One at a time,
# so a package this Ubuntu does not have cannot stop the others from installing.
if ! dpkg -s libfuse2 >/dev/null 2>&1; then
  echo "[qgc] installing runtime libraries (sudo) ..."
  sudo apt-get update -qq || true
  for package in libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor-dev; do
    sudo apt-get install -y "$package" || echo "[qgc] could not install $package; carrying on" >&2
  done
fi

echo "[qgc] launching. It connects to every simulated drone on UDP 14550 by itself."
# FUSE is unreliable under WSL; fall back to unpacking the AppImage.
"$APP" "$@" || "$APP" --appimage-extract-and-run "$@"
