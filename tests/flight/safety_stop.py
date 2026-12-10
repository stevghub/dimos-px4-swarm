#!/usr/bin/env python3
"""Flight test for the separation safety stop. Needs a three-drone simulator running.

    python tests/flight/safety_stop.py

Part 1 puts all three drones on the SAME altitude, spreads them into a wide
line, then turns the line 180 degrees. Drones 1 and 3 have to swap ends, so
they fly straight at drone 2 in the middle. The fleet must stop them.

Part 2 repeats the same turn with the drones on separate altitude layers. Now
the crossing is safe, and the fleet must let it finish.
"""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet
from dimos_swarm.behaviors import Formation, GoHome


def closest_horizontal(fleet: Fleet) -> float:
    best = float("inf")
    for i in range(fleet.count):
        for j in range(i + 1, fleet.count):
            a, b = fleet.position(i), fleet.position(j)
            if abs(a[2] - b[2]) < fleet.min_vertical:
                best = min(best, math.hypot(a[0] - b[0], a[1] - b[1]))
    return best


def fly_swap(fleet: Fleet, spacing: float, unsafe: bool = False) -> tuple[bool, float, bool]:
    """Wide line, then turn it 180 degrees. Returns (stopped by safety, closest same-layer approach, finished).

    `unsafe` forces the line in at the heights the drones are at. `set_behavior` would not: when the drones share
    one height it first gives them separate heights, so that a swap can never meet at one height. That is the
    first line of defence; this test is about the second, the proximity stop that fires if the first is bypassed.
    """
    line = Formation("line", spacing, heading=0.0)
    if unsafe:
        fleet._apply_behavior(line)
    else:
        fleet.set_behavior(line)
    fleet.wait_until_settled(60)
    events_before = len(fleet.events)
    line.turn_to(180.0)
    closest = float("inf")
    end = time.monotonic() + 40
    finished = False
    time.sleep(0.5)
    while time.monotonic() < end:
        closest = min(closest, closest_horizontal(fleet))
        if any("SAFETY" in e for e in fleet.events[events_before:]):
            # keep sampling while the drones brake
            brake_end = time.monotonic() + 5
            while time.monotonic() < brake_end:
                closest = min(closest, closest_horizontal(fleet))
                time.sleep(0.05)
            return True, closest, False
        if fleet.settled():
            finished = True
            break
        time.sleep(0.05)
    return False, closest, finished


def main() -> int:
    fleet = Fleet()
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    failures = 0
    try:
        print("\nPart 1: all drones at 10 m, swapping ends through the middle ...")
        ok, msg = fleet.takeoff([10.0, 10.0, 10.0])
        if not ok:
            print("takeoff failed:", msg)
            return 1
        stopped, closest, _ = fly_swap(fleet, spacing=15.0, unsafe=True)
        good = stopped and closest >= 1.0
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  safety stop fired: {stopped}; closest same-layer approach {closest:.2f} m")
        print("  event:", fleet.events[-1] if fleet.events else "(none)")

        print("\nPart 2: layers 10 / 14 / 18 m, the same swap ...")
        fleet.set_altitudes([10.0, 14.0, 18.0])
        fleet.set_behavior(Formation("line", 15.0, heading=180.0))  # resume from the stop, spread out again
        fleet.wait_until_settled(60)
        events_before = len(fleet.events)
        stopped, closest, finished = fly_swap(fleet, spacing=15.0)
        new_stops = [e for e in fleet.events[events_before:] if "SAFETY" in e]
        good = finished and not new_stops
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  swap completed: {finished}; safety stops: {len(new_stops)}")

        home = GoHome()
        fleet.set_behavior(home)
        end = time.monotonic() + 90
        while time.monotonic() < end and not home.finished():
            time.sleep(0.2)
    finally:
        fleet.land()
        fleet.close()
    print(f"\n{'All checks passed.' if failures == 0 else str(failures) + ' check(s) failed.'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
