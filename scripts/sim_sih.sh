#!/usr/bin/env bash
# Three PX4 drones using PX4's built-in simulator (SIH). No Gazebo, no 3D window.
#
# This is the light option: it runs anywhere PX4 builds, uses little CPU, and
# is what the automated flight tests in this repo run against. Watch the
# drones on QGroundControl's map; all three report to the same QGroundControl.
#
#   ./scripts/sim_sih.sh                three quadcopters, 3 m apart
#   COUNT=5 ./scripts/sim_sih.sh        a different number (1-10)
#   SPACING=5 ./scripts/sim_sih.sh      metres between start points (east-west); 2.5 works too
# Ctrl+C stops every instance this script started. Other simulators on the machine are left
# alone (STOP_OTHER_SIMS=1 stops those too).
#
# It asks for a start point (latitude, longitude) first. To skip the question:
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
mkdir -p "$LOG_DIR"
# shellcheck source=scripts/_sim_common.sh
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_sim_common.sh"
is_number "$SPACING" || { echo "SPACING must be a number of metres, such as 3 or 2.5." >&2; exit 1; }

# Ask where on the map the drones should start. Skipped when PX4_HOME_LAT/LON are already set
# (a script or the README's example), when there is no keyboard, or with ASK_START=0.
#   Paste "latitude, longitude" from a map (Google Maps: right-click a spot, click the numbers to copy).
#   Press Enter to use the place you chose last time (or Zurich the first time).
START_FILE="${START_FILE:-$HOME/.config/dimos-px4-swarm/last_start}"

parse_start() {   # "47.39, 8.54" or "47.39 8.54" -> sets HOME_LAT HOME_LON, or fails
  local text="${1//,/ }" lat lon extra
  read -r lat lon extra <<<"$text"
  [ -n "${lat:-}" ] && [ -n "${lon:-}" ] && [ -z "${extra:-}" ] || return 1
  awk -v a="$lat" -v b="$lon" 'BEGIN {
    if (a !~ /^-?[0-9]+(\.[0-9]+)?$/ || b !~ /^-?[0-9]+(\.[0-9]+)?$/) exit 1
    exit !(a >= -90 && a <= 90 && b >= -180 && b <= 180) }' || return 1
  HOME_LAT="$lat"; HOME_LON="$lon"
}

choose_start() {
  local last="" answer
  [ -r "$START_FILE" ] && last="$(head -n 1 "$START_FILE")"
  local current="${last:-$HOME_LAT, $HOME_LON}"
  echo
  echo "Where on the map should the drones start?"
  echo "  Paste latitude, longitude (Google Maps: right-click a spot, click the numbers to copy)."
  echo "  Example: 37.78097, -122.40688"
  while true; do
    read -r -p "Start point [Enter = $current]: " answer || return 0
    if [ -z "$answer" ]; then answer="$current"; fi
    if parse_start "$answer"; then break; fi
    echo "  That is not a latitude and longitude. Use two numbers, for example: 47.397742, 8.545594"
  done
  mkdir -p "$(dirname "$START_FILE")" 2>/dev/null && printf '%s, %s\n' "$HOME_LAT" "$HOME_LON" >"$START_FILE" 2>/dev/null || true
  echo "[swarm] start point: $HOME_LAT, $HOME_LON"
}

if [ -z "${PX4_HOME_LAT:-}${PX4_HOME_LON:-}" ] && [ "${ASK_START:-1}" != "0" ] && [ -t 0 ] && [ -z "${SOURCED_FOR_TEST:-}" ]; then
  choose_start
fi

clear_previous

cd "$PX4_DIR"
if [ ! -x "$PX4_REL_BIN" ]; then
  echo "[swarm] building PX4 SITL (slow the first time) ..."
  make px4_sitl
fi
on_exit() {
  echo
  echo "[swarm] stopping the instances this script started ..."
  exec 2>/dev/null
  stop_started
  wait || true
}
trap on_exit EXIT
trap 'exit 130' INT TERM

for ((i = 0; i < COUNT; i++)); do
  log="$LOG_DIR/px4_$i.log"
  : >"$log"
  # Shift each drone's start point east by SPACING metres (one degree of
  # longitude is about 111,320 m x cos(latitude)).
  east="$(times "$i" "$SPACING")"
  lon="$(awk -v lon="$HOME_LON" -v lat="$HOME_LAT" -v m="$east" \
    'BEGIN { printf "%.7f", lon + m / (111320 * cos(lat * 3.14159265 / 180)) }')"
  echo "[swarm] starting drone $((i + 1)) (instance $i), $east m east of drone 1 ..."
  PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx \
  PX4_HOME_LAT="$HOME_LAT" PX4_HOME_LON="$lon" PX4_HOME_ALT="$HOME_ALT" \
    start_instance "$log" "$PX4_REL_BIN" -i "$i" -d
  pid="$INSTANCE_PID"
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
