#!/usr/bin/env bash
# Put a box "building" into the running Gazebo world, to have something to circle.
#
#   ./scripts/add_building.sh                     20 x 20 x 30 m, 60 m north of drone 1
#   ./scripts/add_building.sh NORTH EAST          somewhere else (metres from drone 1's start)
#   ./scripts/add_building.sh 60 0 20 20 30       ... with WIDTH DEPTH HEIGHT
#
# Then circle it, clear of the walls:
#   ./scripts/agent.sh call swarm_orbit north=60 east=0 radius=25
#
# STATUS: NOT VERIFIED. It follows Gazebo's documented "create entity" service,
# but it was written without a Gazebo to run it against. The swarm itself does
# not need the box: swarm_orbit circles a point whether or not anything is there.
# Only works with scripts/sim_gazebo.sh (the built-in simulator has no 3D world).
set -euo pipefail

NORTH="${1:-60}"
EAST="${2:-0}"
WIDTH="${3:-20}"
DEPTH="${4:-20}"
HEIGHT="${5:-30}"

command -v gz >/dev/null 2>&1 || { echo "'gz' not found. Is Gazebo installed and the simulator running?" >&2; exit 1; }

WORLD="$(gz topic -l 2>/dev/null | grep -m 1 -e '^/world/.*/clock' | sed 's/\/world\///; s/\/clock//')"
[ -n "$WORLD" ] || { echo "No running Gazebo world found. Start scripts/sim_gazebo.sh first." >&2; exit 1; }

# Gazebo's world axes: x is east, y is north, z is up. The box sits on the ground,
# so its centre is half its height up.
Z="$(awk -v h="$HEIGHT" 'BEGIN { printf "%.2f", h / 2 }')"
SDF="<sdf version='1.9'><model name='building'><static>true</static><link name='link'>\
<collision name='collision'><geometry><box><size>$WIDTH $DEPTH $HEIGHT</size></box></geometry></collision>\
<visual name='visual'><geometry><box><size>$WIDTH $DEPTH $HEIGHT</size></box></geometry>\
<material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material></visual>\
</link></model></sdf>"

echo "[building] adding a ${WIDTH} x ${DEPTH} x ${HEIGHT} m box ${NORTH} m north, ${EAST} m east of drone 1 (world '$WORLD') ..."
gz service -s "/world/$WORLD/create" \
  --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
  --req "sdf: \"$SDF\" pose: {position: {x: $EAST, y: $NORTH, z: $Z}} allow_renaming: true"
echo "[building] if that printed 'data: true', the box is in the world."
