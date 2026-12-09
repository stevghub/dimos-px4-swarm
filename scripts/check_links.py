#!/usr/bin/env python3
"""Check the MAVLink plumbing before flying. Run with the simulator up.

    python scripts/check_links.py            three drones
    python scripts/check_links.py 5          a different number
    python scripts/check_links.py --gcs      only the ground-station port (safe while QGC is closed)

It answers two questions:

  1. Would ONE QGroundControl see every drone? It listens on UDP 14550, the
     port QGroundControl uses, and lists the MAVLink system IDs that arrive.
     Close QGroundControl first: only one program can hold that port.
  2. Can the swarm reach each drone? It listens on each drone's own offboard
     port (14540, 14541, ...) and prints where that drone says it is.
     Stop DimOS first, for the same one-program-per-port reason.

The table also shows why the swarm needs a shared frame. "local" is metres
from each drone's own start point, so every drone reports about zero. "from
drone 1" is worked out from GPS and shows where they really are.
"""
from __future__ import annotations

import math
import os
import sys
import time

from pymavlink import mavutil

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from dimos_swarm.fleet import port_is_free  # noqa: E402

GCS_PORT = 14550
BASE_PORT = 14540
METRES_PER_DEGREE = 111_320.0


def systems_on_gcs_port(seconds: float = 4.0) -> set[int]:
    """Listen where QGroundControl listens and collect the autopilots that show up."""
    # pymavlink would open the port even with QGroundControl on it, and then the two would each
    # get only some of the messages. So look first, and say so instead.
    if not port_is_free("0.0.0.0", GCS_PORT):
        raise OSError("the port is in use")
    link = mavutil.mavlink_connection(f"udpin:0.0.0.0:{GCS_PORT}")
    seen: set[int] = set()
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is not None and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                seen.add(msg.get_srcSystem())
    finally:
        link.close()
    return seen


def read_drone(index: int):
    port = BASE_PORT + index
    if not port_is_free("0.0.0.0", port):
        return "busy"       # listening here as well would take telemetry away from whatever is flying the drone
    link = mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}")
    try:
        if link.wait_heartbeat(timeout=8) is None:
            return None
        local = link.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=4)
        glob = link.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=4)
        return {"drone": index + 1, "port": port, "system": link.target_system, "local": local, "global": glob}
    finally:
        link.close()


def main() -> int:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    count = int(args[0]) if args else 3
    gcs_only = "--gcs" in sys.argv
    problems = 0

    print(f"1. Ground-station port {GCS_PORT} (what QGroundControl listens on) ...")
    try:
        seen = systems_on_gcs_port()
    except OSError as exc:
        print(f"   could not listen on {GCS_PORT} ({exc}). Is QGroundControl running? Close it and retry.")
        seen = set()
        problems += 1
    else:
        wanted = set(range(1, count + 1))
        if wanted <= seen:
            print(f"   OK: systems {sorted(seen)} all arrive on one port, so one QGroundControl shows all {count}.")
        else:
            print(f"   PROBLEM: saw systems {sorted(seen)}, expected {sorted(wanted)}.")
            problems += 1
    if gcs_only:
        return 1 if problems else 0

    print(f"\n2. Each drone's own offboard port ({BASE_PORT}-{BASE_PORT + count - 1}) ...")
    drones = []
    for i in range(count):
        d = read_drone(i)
        if d == "busy":
            print(f"   PROBLEM: drone {i + 1}: UDP {BASE_PORT + i} is in use by another program (DimOS, the demo "
                  "script). Stop it first: only one program can listen to a drone.")
            problems += 1
        elif d is None:
            print(f"   PROBLEM: drone {i + 1}: no heartbeat on UDP {BASE_PORT + i}. "
                  "Is the simulator running, and is DimOS (or anything else) already using that port?")
            problems += 1
        else:
            drones.append(d)
    if not drones:
        return 1
    origin = next((d["global"] for d in drones if d["drone"] == 1 and d["global"] is not None), None)
    origin = origin or next((d["global"] for d in drones if d["global"] is not None), None)
    header = (f"   {'drone':<6}{'system':<8}{'port':<7}{'local N':>9}{'local E':>9}"
              f"{'latitude':>13}{'longitude':>14}{'N from #1':>11}{'E from #1':>11}")
    print(header)
    for d in drones:
        row = f"   {d['drone']:<6}{d['system']:<8}{d['port']:<7}"
        row += f"{d['local'].x:>9.2f}{d['local'].y:>9.2f}" if d["local"] is not None else f"{'-':>9}{'-':>9}"
        if d["global"] is not None and origin is not None:
            lat, lon = d["global"].lat / 1e7, d["global"].lon / 1e7
            lat0, lon0 = origin.lat / 1e7, origin.lon / 1e7
            north = (lat - lat0) * METRES_PER_DEGREE
            east = (lon - lon0) * METRES_PER_DEGREE * math.cos(math.radians(lat0))
            row += f"{lat:>13.7f}{lon:>14.7f}{north:>11.2f}{east:>11.2f}"
        print(row)
        if d["system"] != d["drone"]:
            print(f"   PROBLEM: drone {d['drone']} reports system ID {d['system']}, expected {d['drone']}.")
            problems += 1
    print("\nAll links OK." if problems == 0 else f"\n{problems} problem(s) found.")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
