# Shared by sim_sih.sh and sim_gazebo.sh: starting PX4 instances so that they can be stopped
# again WITHOUT touching anything this launcher did not start.
#
# Each instance is started in its own session (setsid). Whatever it starts in turn (Gazebo's
# server and window, for the first instance) belongs to that session, so stopping the session
# stops all of it and nothing else. The session numbers are written to $LOG_DIR/swarm.pids, so
# a later run can clear up after one that was killed before it could tidy up.
#
# Other simulators on this machine (another PX4 project, your own Gazebo) are left alone. If
# you do want everything stopped, as this launcher used to do, run it with STOP_OTHER_SIMS=1.

SWARM_SESSIONS=()
PID_FILE="${LOG_DIR:?}/swarm.pids"

is_number() {   # a plain decimal number, such as 3 or 2.5
  [[ "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]
}

times() {       # times 2 2.5 -> 5   (bash's own arithmetic is whole numbers only)
  awk -v a="$1" -v b="$2" 'BEGIN { printf "%g", a * b }'
}

start_instance() {   # start_instance LOGFILE COMMAND [ARGS...]; environment comes from the caller
  local log="$1"; shift
  if command -v setsid >/dev/null 2>&1; then
    setsid "$@" >"$log" 2>&1 </dev/null &
  else
    "$@" >"$log" 2>&1 </dev/null &
  fi
  INSTANCE_PID=$!
  SWARM_SESSIONS+=("$INSTANCE_PID")
  echo "$INSTANCE_PID" >>"$PID_FILE"
}

stop_session() {     # stop_session ID SIGNAL: the instance and everything it started
  local id="$1" signal="$2"
  pkill "-$signal" -s "$id" 2>/dev/null || true
  kill "-$signal" "$id" 2>/dev/null || true
}

session_alive() {
  kill -0 "$1" 2>/dev/null || pgrep -s "$1" >/dev/null 2>&1
}

stop_sessions() {    # stop_sessions ID...: ask nicely, then insist
  local id waited=0 alive
  [ "$#" -gt 0 ] || return 0
  for id in "$@"; do stop_session "$id" TERM; done
  while [ "$waited" -lt 20 ]; do
    alive=0
    for id in "$@"; do if session_alive "$id"; then alive=1; fi; done
    [ "$alive" -eq 1 ] || return 0
    sleep 0.1
    waited=$((waited + 1))
  done
  for id in "$@"; do stop_session "$id" KILL; done
}

stop_started() {     # everything this run started
  stop_sessions "${SWARM_SESSIONS[@]}"
  rm -f "$PID_FILE"
}

clear_previous() {   # what an earlier run of this launcher left behind, and only that
  local id leftovers=()
  if [ -r "$PID_FILE" ]; then
    while read -r id; do
      case "$id" in ''|*[!0-9]*) continue ;; esac
      # Only if that number still belongs to a PX4 we started: process numbers get reused.
      if pgrep -s "$id" -f 'bin/px4 -i' >/dev/null 2>&1; then leftovers+=("$id"); fi
    done <"$PID_FILE"
    rm -f "$PID_FILE"
  fi
  if [ "${#leftovers[@]}" -gt 0 ]; then
    echo "[swarm] clearing ${#leftovers[@]} PX4 instance(s) left from a previous run of this launcher ..."
    stop_sessions "${leftovers[@]}"
  fi
  if [ "${STOP_OTHER_SIMS:-0}" = "1" ]; then
    echo "[swarm] STOP_OTHER_SIMS=1: stopping every PX4 and Gazebo simulator on this machine ..."
    pkill -9 -f 'gz sim'     2>/dev/null || true
    pkill -9 -f 'bin/px4 -i' 2>/dev/null || true
    sleep 1
  elif pgrep -f 'bin/px4 -i' >/dev/null 2>&1 || { [ "${1:-}" = "gazebo" ] && pgrep -f 'gz sim' >/dev/null 2>&1; }; then
    echo "[swarm] NOTE: another simulator is already running on this machine and was left alone:" >&2
    pgrep -a -f 'bin/px4 -i' >&2 || true
    if [ "${1:-}" = "gazebo" ]; then pgrep -a -f 'gz sim' >&2 || true; fi
    echo "[swarm] If it uses the same instance numbers or ports, the drones here will not start." >&2
    echo "[swarm] Stop it yourself, or run this again with STOP_OTHER_SIMS=1 to stop everything." >&2
  fi
}
