#!/usr/bin/env python3
"""Flight test: do three drones really stand up as one perfect triangle in one vertical plane?
Needs a three-drone simulator running.

    python tests/flight/upright_triangle.py

Takeoff to 30, 33, 36 m, then an upright ring facing north (6 m sides, drone 1 on top), then a turn to face east.
Measured once the drones have stopped, from where PX4 says they are:

  plane      how far each drone is from the one vertical plane facing the heading (nobody ahead or behind)
  sides      the three straight-line distances between drones (6 m each for a perfect equilateral triangle)
  on top     drone 1 is the highest, the other two are level with each other

Prints the numbers and PASS or FAIL for each.
"""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet, default_connections
from dimos_swarm.behaviors import Formation, GoHome
from dimos_swarm.behaviors.formation import upright_heights

SIDE = 6.0
BASE = 30.0
PLANE_LIMIT_M = 0.8     # tracking error on this simulator is about half a metre
SIDE_LIMIT_M = 0.8
LEVEL_LIMIT_M = 0.7

results: list[tuple[str, bool, str]] = []


def record(step: str, ok: bool, detail: str) -> None:
    results.append((step, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {step}: {detail}", flush=True)


def measure(fleet: Fleet, heading: float, label: str) -> None:
    pts = [fleet.position(i) for i in range(fleet.count)]
    cn = sum(p[0] for p in pts) / fleet.count
    ce = sum(p[1] for p in pts) / fleet.count
    ahead = (math.cos(math.radians(heading)), math.sin(math.radians(heading)))
    off_plane = [abs((p[0] - cn) * ahead[0] + (p[1] - ce) * ahead[1]) for p in pts]
    sides = [math.dist(pts[i], pts[j]) for i in range(3) for j in range(i + 1, 3)]
    record(f"{label}: one vertical plane", max(off_plane) < PLANE_LIMIT_M,
           "distance from the plane " + ", ".join(f"{d:.2f}" for d in off_plane) + f" m (limit {PLANE_LIMIT_M} m)")
    record(f"{label}: equilateral", all(abs(s - SIDE) < SIDE_LIMIT_M for s in sides),
           "sides " + ", ".join(f"{s:.2f}" for s in sides) + f" m (want {SIDE:g})")
    top_ok = pts[0][2] > max(pts[1][2], pts[2][2]) + 3.0 and abs(pts[1][2] - pts[2][2]) < LEVEL_LIMIT_M
    record(f"{label}: drone 1 on top", top_ok, "heights " + ", ".join(f"{p[2]:.2f}" for p in pts) + " m")


def main() -> int:
    fleet = Fleet(default_connections(3))
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    try:
        ok, msg = fleet.takeoff([BASE, BASE + 3.0, BASE + 6.0], timeout=240.0)
        print(msg)
        if not ok:
            return 1
        final = [BASE + u for u in upright_heights("ring", 3, SIDE)]
        formation = Formation("ring", SIDE, 0.0, upright=True)
        print("Standing up: heights " + ", ".join(f"{a:.2f}" for a in final), flush=True)
        fleet.form_upright(formation, final)
        end = time.monotonic() + 150
        time.sleep(3.0)
        while time.monotonic() < end and not (fleet.altitudes == final and fleet.settled(horizontal=0.8, vertical=0.6)):
            time.sleep(0.5)
        time.sleep(3.0)
        measure(fleet, 0.0, "facing north")

        formation.turn_to(90.0)
        print("Turning to face east ...", flush=True)
        time.sleep(3.0)
        end = time.monotonic() + 90
        while time.monotonic() < end and not fleet.settled(horizontal=0.8, vertical=0.6):
            time.sleep(0.5)
        time.sleep(3.0)
        measure(fleet, 90.0, "facing east")
    finally:
        fleet.set_behavior(GoHome())
        end = time.monotonic() + 240
        while time.monotonic() < end and not fleet.settled():
            time.sleep(0.5)
        fleet.land(timeout=180.0)
    print()
    failed = [r for r in results if not r[1]]
    print(f"{len(results) - len(failed)} of {len(results)} checks passed.")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
