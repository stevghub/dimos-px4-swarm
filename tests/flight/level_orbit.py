#!/usr/bin/env python3
"""Flight test: change heights while orbiting, and stacked/level formations. Needs a three-drone simulator running.

    python tests/flight/level_orbit.py

  1. Orbit with no end (laps=0). While it turns, put every drone at ONE height, then back to separate heights.
     The orbit must keep turning and keep its radius and spacing the whole time. Nothing may stop it.
  2. A level line formation: drones fly to their places at separate heights, then come to one height.
  3. A different shape, still level: heights are separated, the new shape is flown, then levelled again.
Throughout: no safety stop, and no two drones closer than 3 m.
"""
from __future__ import annotations

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet, altitude_layers, default_connections, geo
from dimos_swarm.behaviors import Formation, GoHome, Orbit, shape_slots

RESULTS: list[tuple[bool, str]] = []


def check(ok: bool, text: str) -> None:
    RESULTS.append((ok, text))
    print(("  PASS  " if ok else "  FAIL  ") + text, flush=True)


class Closest:
    def __init__(self, fleet: Fleet) -> None:
        self.fleet, self.worst = fleet, 1e9

    def sample(self) -> None:
        pair = self.fleet.closest_pair()
        if pair is not None:
            self.worst = min(self.worst, math.hypot(pair[2], pair[3]))


def run(fleet: Fleet, seconds: float, watch: Closest, each=None) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        watch.sample()
        if each:
            each()
        time.sleep(0.1)


def spread_of(values):
    return max(values) - min(values)


def main() -> int:
    fleet = Fleet(default_connections(3))
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    watch = Closest(fleet)
    try:
        ok, msg = fleet.takeoff()
        print(msg)
        if not ok:
            return 1

        # ---- 1. an orbit that never ends, with the heights changed while it turns -------------------------------
        print("Orbit with no end, radius 15 m:")
        n0, e0, _ = fleet.position(0)
        centre = (n0 + 20.0, e0)
        orbit = Orbit(centre, radius=15.0, speed=2.5, laps=0.0)
        fleet.set_behavior(orbit)
        end = time.monotonic() + 90
        while time.monotonic() < end and orbit.phase != "orbiting":
            watch.sample(); time.sleep(0.2)
        check(orbit.phase == "orbiting", f"orbit started turning (phase {orbit.phase})")
        run(fleet, 6.0, watch)
        before = orbit.laps_done()

        blocker = fleet.level_blocker([20.0, 20.0, 20.0])
        check(blocker is None, f"one height is allowed once everyone is on the circle ({blocker})")
        radius_err: list[float] = []

        def circle_error() -> None:
            for i in range(3):
                n, e, _ = fleet.position(i)
                radius_err.append(abs(math.hypot(n - centre[0], e - centre[1]) - 15.0))

        t0 = time.monotonic()
        fleet.set_altitudes([20.0, 20.0, 20.0])        # what swarm_set_altitudes step=0 does
        run(fleet, 16.0, watch, circle_error)
        alts = [fleet.position(i)[2] for i in range(3)]
        check(spread_of(alts) < 1.0 and abs(alts[0] - 20.0) < 1.0,
              f"all three came to one height while orbiting: {', '.join(f'{a:.1f}' for a in alts)} m")
        turned = orbit.laps_done() - before
        check(turned > 0.3 and orbit.phase == "orbiting",
              f"the orbit kept turning while they changed height: {turned:.2f} laps in {time.monotonic() - t0:.0f} s")
        check(max(radius_err) < 2.5, f"the circle held its radius: worst error {max(radius_err):.2f} m")
        pair_gap = []
        for _ in range(20):
            pos = [fleet.position(i)[:2] for i in range(3)]
            pair_gap.append(min(math.hypot(a[0] - b[0], a[1] - b[1]) for k, a in enumerate(pos) for b in pos[k + 1:]))
            time.sleep(0.1)
        check(min(pair_gap) > 12.0, f"drones at one height stayed spread round the circle: closest {min(pair_gap):.1f} m")
        check(not any("SAFETY STOP" in e for e in fleet.events), "no safety stop while at one height")

        fleet.set_altitudes([14.0, 18.0, 22.0])
        run(fleet, 14.0, watch)
        alts = [fleet.position(i)[2] for i in range(3)]
        check(all(abs(a - t) < 1.0 for a, t in zip(alts, [14.0, 18.0, 22.0])) and orbit.phase == "orbiting",
              f"back to separate heights, orbit still turning: {', '.join(f'{a:.1f}' for a in alts)} m")

        # ---- 2. a level formation ----------------------------------------------------------------------------
        print("Level line formation, 8 m spacing:")
        t0 = time.monotonic()
        fleet.form(Formation("line", 8.0, heading=0.0), level=True)
        seen_separate = False
        end = time.monotonic() + 100
        while time.monotonic() < end:
            watch.sample()
            alts = [fleet.position(i)[2] for i in range(3)]
            if spread_of(alts) > 2.0:
                seen_separate = True
            if seen_separate and spread_of(alts) < 0.8 and fleet.settled(horizontal=1.0):
                break
            time.sleep(0.2)
        alts = [fleet.position(i)[2] for i in range(3)]
        check(spread_of(alts) < 0.8, f"level: heights {', '.join(f'{a:.1f}' for a in alts)} m after {time.monotonic() - t0:.0f} s")
        check(seen_separate, "they were at separate heights while flying to their places")
        slots = [geo.rotate_to_north_east(f, r, 0.0) for f, r in shape_slots("line", 3, 8.0)]
        actual = [fleet.position(i)[:2] for i in range(3)]
        an, ae = sum(p[0] for p in actual) / 3, sum(p[1] for p in actual) / 3
        sn, se = sum(s[0] for s in slots) / 3, sum(s[1] for s in slots) / 3
        shape_err = max(math.hypot((p[0] - an) - (s[0] - sn), (p[1] - ae) - (s[1] - se)) for p, s in zip(actual, slots))
        check(shape_err < 1.0, f"level line: shape error {shape_err:.2f} m")

        # ---- 3. another shape from level ------------------------------------------------------------------------
        print("Different shape from level (vee, 8 m):")
        fleet.form(Formation("vee", 8.0, heading=0.0), level=True)
        time.sleep(4.0)
        alts_mid = [fleet.position(i)[2] for i in range(3)]
        check(spread_of(alts_mid) > 1.5, f"they separated before changing shape: {', '.join(f'{a:.1f}' for a in alts_mid)} m")
        end = time.monotonic() + 100
        while time.monotonic() < end:
            watch.sample()
            alts = [fleet.position(i)[2] for i in range(3)]
            if spread_of(alts) < 0.8 and fleet.settled(horizontal=1.0):
                break
            time.sleep(0.2)
        alts = [fleet.position(i)[2] for i in range(3)]
        check(spread_of(alts) < 0.8, f"level again in the new shape: {', '.join(f'{a:.1f}' for a in alts)} m")
        check(not any("SAFETY STOP" in e for e in fleet.events), "no safety stop in any of it")
        check(watch.worst > 3.0, f"closest any two drones came: {watch.worst:.1f} m")
    finally:
        fleet.set_behavior(GoHome())
        fleet.wait_until_settled(90)
        fleet.land()
        fleet.close()
    failed = [t for ok, t in RESULTS if not ok]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks passed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
