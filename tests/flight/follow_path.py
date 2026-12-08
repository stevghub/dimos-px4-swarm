#!/usr/bin/env python3
"""Flight test: do the followers fly the path the leader flew? Needs a three-drone simulator running.

    python tests/flight/follow_path.py

Drone 1 leads 40 m north and then 40 m east. Followers 6 m of path behind each other should go THROUGH the
corner the leader turned at, not cut across it. Two things are measured once the leader is well under way:

  off path   how far each follower is from the line the leader actually flew (its recorded positions)
  corner     the closest any follower came to the corner point

A follower that merely tracks "so many metres behind the leader's heading" cuts the corner. Measured on this
simulator, that old method was up to 4.0 m off the path and came no closer than 2.0 m to the corner; the path
method stays within 0.8 m and passes within 0.15 m. The limits below sit between the two. Prints the numbers and PASS or FAIL for each.
"""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet, default_connections
from dimos_swarm.behaviors import FollowLeader, GoHome

GAP = 6.0


def distance_to_path(path, n, e):
    best = math.inf
    for (n1, e1), (n2, e2) in zip(path, path[1:]):
        sn, se = n2 - n1, e2 - e1
        length2 = sn * sn + se * se
        t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, ((n - n1) * sn + (e - e1) * se) / length2))
        best = min(best, math.hypot(n - (n1 + t * sn), e - (e1 + t * se)))
    return best


def main() -> int:
    count = int(sys.argv[sys.argv.index("--count") + 1]) if "--count" in sys.argv else 3
    fleet = Fleet(default_connections(count))
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    try:
        ok, msg = fleet.takeoff()
        print(msg)
        if not ok:
            return 1
        follow = FollowLeader(leader=0, gap=GAP, speed=2.0)
        fleet.set_behavior(follow)
        fleet.wait_until_settled(30)
        start_n, start_e, _ = fleet.position(0)
        corner = (start_n + 40.0, start_e)
        path: list[tuple[float, float]] = []
        length = 0.0
        off: list[float] = []
        where: list[tuple[int, float]] = []   # which follower, and how far the leader had flown
        locked_on: set[int] = set()           # followers that have reached their own place on the path once
        miss: list[float] = []

        def watch() -> None:
            nonlocal length
            ln, le, _ = fleet.position(0)
            if not path or math.hypot(ln - path[-1][0], le - path[-1][1]) >= 0.5:
                if path:
                    length += math.hypot(ln - path[-1][0], le - path[-1][1])
                path.append((ln, le))
            if math.hypot(*fleet.velocity(0)) < 1.0:
                return
            targets = fleet.current_targets()
            for i in range(1, count):
                n, e, _ = fleet.position(i)
                # Judge a follower only once it has reached its own place on the path: until then it is
                # still catching up, which is not a tracking error.
                # ... and only once the leader has flown further than this follower trails it by, because until
                # then the follower's place is on the straight line behind the start, not on the path.
                if length < follow.slot(i)[0] + 2.0:
                    continue
                if i not in locked_on:
                    if targets and math.hypot(n - targets[i].north, e - targets[i].east) < 1.5:
                        locked_on.add(i)
                    else:
                        continue
                off.append(distance_to_path(path, n, e))
                where.append((i + 1, length))
                if ln > start_n + 30.0 or le > start_e + 0.5:
                    miss.append(math.hypot(n - corner[0], e - corner[1]))

        for goal, seconds in (((40.0, 0.0), 24.0), ((0.0, 40.0), 26.0)):
            follow.lead_by(*goal)
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                watch()
                time.sleep(0.1)
        worst_off, mean_off = max(off), sum(off) / len(off)
        nearest = min(miss)
        worst_at = where[off.index(worst_off)]
        print(f"worst sample: drone {worst_at[0]}, when the leader had flown {worst_at[1]:.0f} m")
        print(f"off path: mean {mean_off:.2f} m, worst {worst_off:.2f} m   (pass: worst under 2.0 m)")
        print(f"corner:   closest follower came within {nearest:.2f} m   (pass: under 1.0 m)")
        passed = worst_off < 2.0 and nearest < 1.0
        print("PASS" if passed else "FAIL")
        return 0 if passed else 1
    finally:
        fleet.set_behavior(GoHome())
        fleet.wait_until_settled(90)
        fleet.land()
        fleet.close()


if __name__ == "__main__":
    sys.exit(main())
