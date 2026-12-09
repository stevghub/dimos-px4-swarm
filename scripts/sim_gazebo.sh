#!/usr/bin/env bash
# Three PX4 x500 quadcopters in ONE Gazebo world, with the 3D view.
#
#   ./scripts/sim_gazebo.sh               three gz_x500, 3 m apart (east-west)
#   COUNT=5 ./scripts/sim_gazebo.sh       a different number of drones (1-10)
#   SPACING=5 ./scripts/sim_gazebo.sh     metres between start points; 2.5 works too
#   HEADLESS=1 ./scripts/sim_gazebo.sh    no 3D window (lighter)
#   CAMERA=down ./scripts/sim_gazebo.sh   a fixed camera on every drone, looking straight down
#                                         (PX4's x500_mono_cam_down: 1280x960, 30 Hz, 100 degrees wide)
# Ctrl+C stops every instance this script started, and the Gazebo it started. Other simulators
# on the machine are left alone (STOP_OTHER_SIMS=1 stops those too).
#
# Drone numbering used everywhere in this repo:
#   drone 1 = PX4 instance 0 = MAVLink system 1 = offboard UDP 14540
#   drone 2 = PX4 instance 1 = MAVLink system 2 = offboard UDP 14541
#   drone 3 = PX4 instance 2 = MAVLink system 3 = offboard UDP 14542
# Every instance also sends its ground-station link to UDP 14550, which is why
# ONE QGroundControl shows all of them (scripts/qgc.sh).
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
COUNT="${COUNT:-3}"
SPACING="${SPACING:-3}"
# CAMERA picks the airframe: 4001 is PX4's plain x500, 4014 is the x500 with a camera fixed under it,
# pointing at the ground. SIH (scripts/sim_sih.sh) has no camera at all.
CAMERA="${CAMERA:-none}"
case "$CAMERA" in
  none) MODEL="${MODEL:-gz_x500}";                 AUTOSTART="${AUTOSTART:-4001}" ;;
  down) MODEL="${MODEL:-gz_x500_mono_cam_down}";   AUTOSTART="${AUTOSTART:-4014}" ;;
  *) echo "CAMERA must be none or down." >&2; exit 1 ;;
esac
LOG_DIR="${LOG_DIR:-$HOME/.px4-swarm-logs}"
READY_TIMEOUT="${READY_TIMEOUT:-180}"   # seconds to wait for each instance to boot
PX4_REL_BIN="./build/px4_sitl_default/bin/px4"

[ -d "$PX4_DIR" ] || { echo "PX4 not found at $PX4_DIR (set PX4_DIR)." >&2; exit 1; }
case "$COUNT" in ''|*[!0-9]*) echo "COUNT must be a whole number." >&2; exit 1 ;; esac
[ "$COUNT" -ge 1 ] && [ "$COUNT" -le 10 ] || { echo "COUNT must be between 1 and 10." >&2; exit 1; }
mkdir -p "$LOG_DIR"
# shellcheck source=scripts/_sim_common.sh
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_sim_common.sh"
is_number "$SPACING" || { echo "SPACING must be a number of metres, such as 3 or 2.5." >&2; exit 1; }

# A Gazebo server left over from an earlier run of this launcher makes the next launch hang.
clear_previous gazebo

cd "$PX4_DIR"
echo "[swarm] building PX4 SITL (slow the first time, quick afterwards) ..."
make px4_sitl

wait_until_ready() {
  local log="$1" pid="$2" waited=0
  until grep -q 'Startup script returned successfully' "$log" 2>/dev/null; do
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "[swarm] an instance exited during startup. Last lines of $log:" >&2
      tail -n 20 "$log" >&2 || true
      return 1
    fi
    if [ "$waited" -ge "$READY_TIMEOUT" ]; then
      echo "[swarm] gave up after ${READY_TIMEOUT}s. Last lines of $log:" >&2
      tail -n 20 "$log" >&2 || true
      return 1
    fi
    sleep 1
    waited=$((waited + 1))
  done
}

on_exit() {
  echo
  echo "[swarm] stopping the instances and the Gazebo this script started ..."
  exec 2>/dev/null   # silence bash's "Killed" line for every instance it is about to stop
  stop_started
  wait || true
}
trap on_exit EXIT
trap 'exit 130' INT TERM

PIDS=()
for ((i = 0; i < COUNT; i++)); do
  log="$LOG_DIR/px4_$i.log"
  pose="$(times "$i" "$SPACING"),0"   # x,y in metres in the Gazebo world; x is east, y is north
  : >"$log"
  echo "[swarm] starting drone $((i + 1)) (instance $i) at pose $pose ..."
  if [ "$i" -eq 0 ]; then
    # The first instance starts the Gazebo server (and the 3D window unless HEADLESS=1).
    PX4_SYS_AUTOSTART="$AUTOSTART" PX4_SIM_MODEL="$MODEL" PX4_GZ_MODEL_POSE="$pose" \
      start_instance "$log" "$PX4_REL_BIN" -i "$i" -d
  else
    # Later instances join the Gazebo server that is already running.
    # PX4_GZ_NO_FOLLOW keeps the 3D camera on drone 1 instead of jumping to each new drone.
    PX4_GZ_STANDALONE=1 PX4_GZ_NO_FOLLOW=1 \
    PX4_SYS_AUTOSTART="$AUTOSTART" PX4_SIM_MODEL="$MODEL" PX4_GZ_MODEL_POSE="$pose" \
      start_instance "$log" "$PX4_REL_BIN" -i "$i" -d
  fi
  PIDS+=("$INSTANCE_PID")
  wait_until_ready "$log" "${PIDS[$i]}"
done

echo
echo "[swarm] $COUNT drone(s) running in Gazebo:"
printf '  %-7s %-9s %-10s %-13s %s\n' "drone" "instance" "system ID" "offboard UDP" "log"
for ((i = 0; i < COUNT; i++)); do
  printf '  %-7s %-9s %-10s %-13s %s\n' "$((i + 1))" "$i" "$((i + 1))" "$((14540 + i))" "$LOG_DIR/px4_$i.log"
done
echo
echo "Start QGroundControl next (scripts/qgc.sh): it lists all $COUNT vehicles, and PX4 may refuse to arm without it."
echo "Ctrl+C here stops everything."
wait
