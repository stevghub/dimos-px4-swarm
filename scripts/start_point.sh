#!/usr/bin/env bash
# The start-point question, shared by scripts/sim_sih.sh and scripts/agent.sh (they `source` this file).
#
# Before sourcing, set HOME_LAT and HOME_LON to the default start. `ask_start_point` then asks where on the map the
# drones should start and leaves the answer in HOME_LAT and HOME_LON. It asks only when PX4_HOME_LAT/LON are not
# already set, there is a keyboard, and ASK_START is not 0.
# Ask where on the map the drones should start. Skipped when PX4_HOME_LAT/LON are already set
# (a script or the README's example), when there is no keyboard, or with ASK_START=0.
#   Type a city or an address ("Golden Gate Bridge", "1 Market St, San Francisco"),
#   or paste "latitude, longitude" from a map (Google Maps: right-click a spot, click the numbers to copy).
#   Press Enter to use the place you chose last time (or Zurich the first time).
START_FILE="${START_FILE:-$HOME/.config/dimos-px4-swarm/last_start}"
FIND_START="${FIND_START:-$(dirname "${BASH_SOURCE[0]}")/find_start.py}"

parse_start() {   # "47.39, 8.54" or "47.39 8.54" -> sets HOME_LAT HOME_LON, or fails
  local text="${1//,/ }" lat lon extra
  read -r lat lon extra <<<"$text"
  [ -n "${lat:-}" ] && [ -n "${lon:-}" ] && [ -z "${extra:-}" ] || return 1
  awk -v a="$lat" -v b="$lon" 'BEGIN {
    if (a !~ /^-?[0-9]+(\.[0-9]+)?$/ || b !~ /^-?[0-9]+(\.[0-9]+)?$/) exit 1
    exit !(a >= -90 && a <= 90 && b >= -180 && b <= 180) }' || return 1
  HOME_LAT="$lat"; HOME_LON="$lon"
}

lookup_start() {   # a city or address -> sets HOME_LAT HOME_LON after the user confirms what was found
  local found lat lon source name ok
  command -v python3 >/dev/null 2>&1 || { echo "  python3 is needed to look up names. Enter latitude, longitude instead."; return 1; }
  echo "  Looking up '$1' ..."
  if ! found="$(python3 "$FIND_START" "$1" 2>&1)"; then
    echo "  $found"
    echo "  Try a more exact name, or enter latitude, longitude."
    return 1
  fi
  IFS=$'\t' read -r lat lon source name <<<"$found"
  echo "  Found ($source): $name"
  echo "  at $lat, $lon"
  read -r -p "  Start here? [Y/n]: " ok || return 1
  case "$ok" in n|N|no|NO) return 1 ;; esac
  HOME_LAT="$lat"; HOME_LON="$lon"
}

choose_start() {
  local last="" answer
  [ -r "$START_FILE" ] && last="$(head -n 1 "$START_FILE")"
  local current="${last:-$HOME_LAT, $HOME_LON}"
  echo
  echo "Where on the map should the drones start?"
  echo "  Type a city or an address, or paste latitude, longitude."
  echo "  Examples: Golden Gate Bridge   |   Zurich   |   37.78097, -122.40688"
  while true; do
    read -r -p "Start point [Enter = $current]: " answer || return 0
    if [ -z "$answer" ]; then answer="$current"; fi
    if parse_start "$answer"; then break; fi
    if lookup_start "$answer"; then break; fi
  done
  mkdir -p "$(dirname "$START_FILE")" 2>/dev/null && printf '%s, %s\n' "$HOME_LAT" "$HOME_LON" >"$START_FILE" 2>/dev/null || true
  echo "[swarm] start point: $HOME_LAT, $HOME_LON"
}

ask_start_point() {
  if [ -z "${PX4_HOME_LAT:-}${PX4_HOME_LON:-}" ] && [ "${ASK_START:-1}" != "0" ] && [ -t 0 ] && [ -z "${SOURCED_FOR_TEST:-}" ]; then
    choose_start
  fi
}
