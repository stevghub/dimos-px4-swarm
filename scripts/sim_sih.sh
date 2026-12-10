#!/usr/bin/env bash
# Three PX4 drones using PX4's built-in simulator (SIH). No Gazebo, no 3D window.
#
# This is the light option: it runs anywhere PX4 builds, uses little CPU, and
# is what the automated flight tests in this repo run against. Watch the
# drones on QGroundControl's map; all three report to the same QGroundControl.
#
#   ./scripts/sim_sih.sh                three quadcopters, 3 m apart
#   COUNT=5 ./scripts/sim_sih.sh        a different number (1-10)
#   SPACING=5 ./scripts/sim_sih.sh      metres between start points (east-west)
# Ctrl+C stops every instance.
#
# It asks for a start point first (a city, an address, or latitude, longitude). To skip the question:
#   PX4_HOME_LAT=37.78097 PX4_HOME_LON=-122.40688 ./scripts/sim_sih.sh     or     ASK_START=0 ./scripts/sim_sih.sh
#
# Drone numbering used everywhere in this repo:
#   drone 1 = PX4 instance 0 = MAVLink system 1 = offboard UDP 14540
#   drone 2 = PX4 instance 1 = MAVLink system 2 = offboard UDP 14541
#   drone 3 = PX4 instance 2 = MAVLink system 3 = offboard UDP 14542
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
COUNT="${COUNT:-3}"
SPACING="${SPACING:-3}"
HOME_LAT="${PX4_HOME_LAT:-47.397742}"
HOME_LON="${PX4_HOME_LON:-8.545594}"
HOME_ALT="${PX4_HOME_ALT:-488}"
LOG_DIR="${LOG_DIR:-$HOME/.px4-swarm-logs}"
READY_TIMEOUT="${READY_TIMEOUT:-120}"
PX4_REL_BIN="./build/px4_sitl_default/bin/px4"

[ -d "$PX4_DIR" ] || { echo "PX4 not found at $PX4_DIR (set PX4_DIR)." >&2; exit 1; }
case "$COUNT" in ''|*[!0-9]*) echo "COUNT must be a whole number." >&2; exit 1 ;; esac
[ "$COUNT" -ge 1 ] && [ "$COUNT" -le 10 ] || { echo "COUNT must be between 1 and 10." >&2; exit 1; }

# shellcheck source=start_point.sh
source "$(dirname "${BASH_SOURCE[0]}")/start_point.sh"
ask_start_point

stop_all() {
  pkill -9 -f 'bin/px4 -i' 2>/dev/null || true
}

if pgrep -f 'bin/px4 -i' >/dev/null 2>&1; then
  echo "[swarm] clearing PX4 instances left from a previous run ..."
  stop_all
  sleep 1
fi

cd "$PX4_DIR"
if [ ! -x "$PX4_REL_BIN" ]; then
  echo "[swarm] building PX4 SITL (slow the first time) ..."
  make px4_sitl
fi
mkdir -p "$LOG_DIR"

on_exit() {
  echo
  echo "[swarm] stopping all instances ..."
  exec 2>/dev/null
  stop_all
  wait || true
}
trap on_exit EXIT
trap 'exit 130' INT TERM

for ((i = 0; i < COUNT; i++)); do
  log="$LOG_DIR/px4_$i.log"
  : >"$log"
  # Shift each drone's start point east by SPACING metres (one degree of
  # longitude is about 111,320 m x cos(latitude)).
  lon="$(awk -v lon="$HOME_LON" -v lat="$HOME_LAT" -v m="$((i * SPACING))" \
    'BEGIN { printf "%.7f", lon + m / (111320 * cos(lat * 3.14159265 / 180)) }')"
  echo "[swarm] starting drone $((i + 1)) (instance $i), $((i * SPACING)) m east of drone 1 ..."
  PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx \
  PX4_HOME_LAT="$HOME_LAT" PX4_HOME_LON="$lon" PX4_HOME_ALT="$HOME_ALT" \
    "$PX4_REL_BIN" -i "$i" -d >"$log" 2>&1 </dev/null &
  pid=$!
  waited=0
  until grep -q 'Startup script returned successfully' "$log" 2>/dev/null; do
    if ! kill -0 "$pid" 2>/dev/null || [ "$waited" -ge "$READY_TIMEOUT" ]; then
      echo "[swarm] drone $((i + 1)) did not start. Last lines of $log:" >&2
      tail -n 20 "$log" >&2 || true
      exit 1
    fi
    sleep 1
    waited=$((waited + 1))
  done
done

echo
echo "[swarm] $COUNT drone(s) running on PX4's built-in simulator:"
printf '  %-7s %-9s %-10s %-13s %s\n' "drone" "instance" "system ID" "offboard UDP" "log"
for ((i = 0; i < COUNT; i++)); do
  printf '  %-7s %-9s %-10s %-13s %s\n' "$((i + 1))" "$i" "$((i + 1))" "$((14540 + i))" "$LOG_DIR/px4_$i.log"
done
echo
echo "Start QGroundControl next (scripts/qgc.sh): it lists all $COUNT vehicles, and PX4 will not arm without it."
echo "Ctrl+C here stops everything."
wait
