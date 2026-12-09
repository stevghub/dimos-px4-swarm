#!/usr/bin/env python3
"""Flight test for the separation safety stop, and for turning a level formation. Needs a three-drone simulator running.

    python tests/flight/safety_stop.py

The fleet no longer lets a command put two drones on a collision course at one height: a
new behaviour from one height separates the drones first, and a turn swings the formation
round as a rigid shape. So to test the stop itself, part 1 goes behind the fleet's back: a
behaviour written for this test sends drones 1 and 3 straight through drone 2's place, and
the heights are set level directly. The fleet must stop them.

Part 2 repeats the same swap with the drones on separate altitude layers. Now the crossing
is safe, and the fleet must let it finish.

Part 3 is the case that used to trip the stop by accident: a level line formation turned
right round. It must now turn as one rigid shape, with no stop and nobody closing in.
"""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet
from dimos_swarm.behaviors import Behavior, Formation, GoHome, Target


class Swap(Behavior):
    """Test only: hold the places the drones are in; `swap()` sends drones 1 and 3 to each other's place,
    in straight lines through the middle. Nothing in the swarm proper asks for this."""

    name = "swap ends (test)"

    def __init__(self) -> None:
        self.spots: list[tuple[float, float]] = []
        self.goal: list[tuple[float, float]] = []

    def start(self, fleet: Fleet) -> None:
        self.spots = [(ref.north, ref.east) for ref in fleet.refs]
        self.goal = list(self.spots)

    def swap(self) -> None:
        self.goal[0], self.goal[-1] = self.goal[-1], self.goal[0]

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        return [Target(north, east, fleet.altitudes[i]) for i, (north, east) in enumerate(self.goal)]


def closest_horizontal(fleet: Fleet) -> float:
    best = float("inf")
    for i in range(fleet.count):
        for j in range(i + 1, fleet.count):
            a, b = fleet.position(i), fleet.position(j)
            if abs(a[2] - b[2]) < fleet.min_vertical:
                best = min(best, math.hypot(a[0] - b[0], a[1] - b[1]))
    return best


def closest_any(fleet: Fleet) -> float:
    return min(
        math.dist(fleet.position(i), fleet.position(j)) for i in range(fleet.count) for j in range(i + 1, fleet.count)
    )


def wait_for_heights(fleet: Fleet, seconds: float = 30.0) -> bool:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if all(abs(fleet.position(i)[2] - fleet.altitudes[i]) < 0.7 for i in range(fleet.count)):
            return True
        time.sleep(0.2)
    return False


def fly_swap(fleet: Fleet, spacing: float, heights: list[float]) -> tuple[bool, float, bool]:
    """Wide line, the given heights, then drones 1 and 3 swap ends through the middle.
    Returns (stopped by safety, closest same-layer approach, finished)."""
    fleet.set_behavior(Formation("line", spacing, heading=0.0))
    fleet.wait_until_settled(60)
    swap = Swap()
    fleet.set_behavior(swap)
    fleet.set_altitudes(heights)          # directly: the checks that guard a shared height are what is being bypassed
    wait_for_heights(fleet)
    events_before = len(fleet.events)
    swap.swap()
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


def fly_level_turn(fleet: Fleet, spacing: float) -> tuple[bool, float, float, bool]:
    """A level line, turned right round. Returns (stopped by safety, gap before, closest during, finished)."""
    line = Formation("line", spacing, heading=0.0)
    fleet.form(line, level=True)
    end = time.monotonic() + 120
    while time.monotonic() < end:
        heights = [fleet.position(i)[2] for i in range(fleet.count)]
        if max(heights) - min(heights) < 0.8 and fleet.settled(horizontal=1.0):
            break
        time.sleep(0.2)
    time.sleep(2.0)
    gap_before = closest_any(fleet)
    events_before = len(fleet.events)
    line.turn_to(180.0)
    closest = float("inf")
    end = time.monotonic() + 90
    time.sleep(0.5)
    while time.monotonic() < end:
        closest = min(closest, closest_any(fleet))
        if any("SAFETY" in e for e in fleet.events[events_before:]):
            return True, gap_before, closest, False
        if fleet.settled(horizontal=1.0):
            return False, gap_before, closest, True
        time.sleep(0.05)
    return False, gap_before, closest, False


def main() -> int:
    fleet = Fleet()
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    failures = 0
    try:
        print("\nPart 1: all drones at 12 m, drones 1 and 3 swapping ends through the middle ...")
        ok, msg = fleet.takeoff([10.0, 14.0, 18.0])
        if not ok:
            print("takeoff failed:", msg)
            return 1
        stopped, closest, _ = fly_swap(fleet, spacing=15.0, heights=[12.0, 12.0, 12.0])
        good = stopped and closest >= 1.0
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  safety stop fired: {stopped}; closest same-layer approach {closest:.2f} m")
        print("  event:", fleet.events[-1] if fleet.events else "(none)")

        print("\nPart 2: layers 10 / 14 / 18 m, the same swap ...")
        events_before = len(fleet.events)
        stopped, closest, finished = fly_swap(fleet, spacing=15.0, heights=[10.0, 14.0, 18.0])
        new_stops = [e for e in fleet.events[events_before:] if "SAFETY" in e]
        good = finished and not new_stops
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  swap completed: {finished}; safety stops: {len(new_stops)}")

        print("\nPart 3: a level line, 8 m spacing, turned right round ...")
        stopped, gap_before, closest, finished = fly_level_turn(fleet, spacing=8.0)
        good = finished and not stopped and closest > gap_before - 2.0
        failures += 0 if good else 1
        print(
            f"  {'PASS' if good else 'FAIL'}  turn completed: {finished}; safety stop: {stopped}; "
            f"closest any two drones came {closest:.2f} m (they were {gap_before:.2f} m apart before the turn)"
        )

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
