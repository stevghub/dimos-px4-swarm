#!/usr/bin/env python3
"""Fly every swarm behaviour in turn, with no DimOS and no LLM, and measure the result.

Run it with a three-drone simulator already up (scripts/sim_gazebo.sh or
scripts/sim_sih.sh):

    python scripts/swarm_demo.py            the full tour, about five minutes
    python scripts/swarm_demo.py --quick    takeoff, one formation, land

It is both a demo to watch in QGroundControl and the repo's flight test: each
step prints what it measured and PASS or FAIL against a tolerance.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from dimos_swarm import (
    Fleet,
    default_connections,
    geo,
)
from dimos_swarm.behaviors import FollowLeader, Formation, GoHome, Orbit, shape_slots

results: list[tuple[str, bool, str]] = []


def record(step: str, ok: bool, detail: str) -> None:
    results.append((step, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {step}: {detail}", flush=True)


def shape_error(fleet: Fleet, slots_north_east: list[tuple[float, float]]) -> float:
    """Worst distance (m) between where a drone sits in the group and where its slot says.

    Compared relative to the group's own centre, so it measures the SHAPE and
    ignores where the whole formation happens to be.
    """
    actual = [fleet.position(i)[:2] for i in range(fleet.count)]
    an = sum(p[0] for p in actual) / fleet.count
    ae = sum(p[1] for p in actual) / fleet.count
    sn = sum(s[0] for s in slots_north_east) / fleet.count
    se = sum(s[1] for s in slots_north_east) / fleet.count
    return max(
        math.hypot((p[0] - an) - (s[0] - sn), (p[1] - ae) - (s[1] - se)) for p, s in zip(actual, slots_north_east)
    )


def slots_for(shape: str, count: int, spacing: float, heading: float) -> list[tuple[float, float]]:
    return [geo.rotate_to_north_east(f, r, heading) for f, r in shape_slots(shape, count, spacing)]


class Watch:
    """Samples the fleet while something is happening and keeps the worst numbers seen."""

    def __init__(self, fleet: Fleet) -> None:
        self.fleet = fleet
        self.min_3d = float("inf")
        self.min_horizontal_same_layer = float("inf")

    def sample(self) -> None:
        pair = self.fleet.closest_pair()
        if pair is not None:
            _, _, h, v = pair
            self.min_3d = min(self.min_3d, math.hypot(h, v))
            if v < self.fleet.min_vertical:
                self.min_horizontal_same_layer = min(self.min_horizontal_same_layer, h)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--count", type=int, default=3, help="number of drones (default 3)")
    parser.add_argument("--quick", action="store_true", help="takeoff, one formation, land")
    parser.add_argument("--spacing", type=float, default=6.0, help="formation spacing in metres")
    args = parser.parse_args()

    fleet = Fleet(default_connections(args.count))
    watch = Watch(fleet)
    print("Connecting ...", flush=True)
    ok, msg = fleet.connect()
    record("connect", ok, msg)
    if not ok:
        return 1

    def wait(seconds: float, each=None) -> None:  # type: ignore[no-untyped-def]
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            watch.sample()
            if each is not None:
                each()
            time.sleep(0.1)

    def settle(timeout: float = 60.0) -> bool:
        end = time.monotonic() + timeout
        time.sleep(0.2)
        while time.monotonic() < end:
            watch.sample()
            if fleet.settled():
                wait(2.0)  # let the last wobble die down before measuring
                return True
            time.sleep(0.1)
        return False

    try:
        # ---- takeoff to altitude layers --------------------------------------
        print("\nTakeoff to 10 / 13 / 16 m ...", flush=True)
        ok, msg = fleet.takeoff()
        alts = ", ".join(f"{fleet.position(i)[2]:.1f}" for i in range(fleet.count))
        record("takeoff to altitude layers", ok, f"{msg} Altitudes: {alts} m")
        if not ok:
            return 1

        # ---- formations ---------------------------------------------------------
        shapes = ["vee"] if args.quick else ["vee", "line", "x", "column", "ring", "echelon"]
        formation = None
        for shape in shapes:
            print(f"\nFormation '{shape}' ...", flush=True)
            formation = Formation(shape, args.spacing, heading=0.0)
            fleet.set_behavior(formation)
            arrived = settle()
            err = shape_error(fleet, slots_for(shape, fleet.count, args.spacing, 0.0))
            record(f"formation {shape}", arrived and err < 1.0, f"shape error {err:.2f} m")

        if not args.quick and formation is not None:
            # ---- move the formation as a rigid shape ------------------------------
            print("\nMoving the formation 30 m north, 20 m east ...", flush=True)
            formation = Formation("vee", args.spacing, heading=0.0)
            fleet.set_behavior(formation)
            settle()
            formation.move_by(30.0, 20.0)
            worst = 0.0
            ideal = slots_for("vee", fleet.count, args.spacing, 0.0)

            def track() -> None:
                nonlocal worst
                worst = max(worst, shape_error(fleet, ideal))

            wait(1.0)
            end = time.monotonic() + 60
            while time.monotonic() < end and not (
                fleet.settled() and geo.distance(*formation.center, *formation.center_goal) < 0.1
            ):
                watch.sample()
                track()
                time.sleep(0.1)
            record("formation move (shape held while travelling)", worst < 1.5, f"worst shape error in transit {worst:.2f} m")

            print("\nTurning the formation to face east ...", flush=True)
            formation.turn_to(90.0)
            arrived = settle()
            err = shape_error(fleet, slots_for("vee", fleet.count, args.spacing, 90.0))
            record("formation turn", arrived and err < 1.0, f"shape error {err:.2f} m")

            # ---- follow the leader ---------------------------------------------------
            print("\nFollow the leader: drone 1 leads 40 m north, then 40 m east ...", flush=True)
            follow = FollowLeader(leader=0, gap=args.spacing, speed=2.0)
            fleet.set_behavior(follow)
            settle(30)
            gap_errors: list[float] = []

            def gaps() -> None:
                ln, le, _ = fleet.position(0)
                speed = math.hypot(*fleet.velocity(0))
                if speed < 1.5:
                    return  # only judge the trail while the leader is properly under way
                place = 0
                for i in range(1, fleet.count):
                    place += 1
                    n, e, _ = fleet.position(i)
                    gap_errors.append(abs(geo.distance(ln, le, n, e) - args.spacing * place))

            follow.lead_by(40.0, 0.0)
            wait(24.0, gaps)
            follow.lead_by(0.0, 40.0)
            wait(26.0, gaps)
            settle(30)
            worst_gap = max(gap_errors) if gap_errors else float("nan")
            mean_gap = sum(gap_errors) / len(gap_errors) if gap_errors else float("nan")
            ln, le, _ = fleet.position(0)
            behind = all(fleet.position(i)[1] < le - 2.0 for i in range(1, fleet.count))  # leader went east last
            record(
                "follow the leader",
                bool(gap_errors) and mean_gap < 2.0 and behind,
                f"gap error while travelling: mean {mean_gap:.2f} m, worst {worst_gap:.2f} m; followers trail behind: {behind}",
            )

            # ---- change the altitude layers --------------------------------------------
            print("\nNew altitude layers: 20 / 12 / 16 m ...", flush=True)
            new_alts = [20.0, 12.0, 16.0][: fleet.count]
            fleet.set_altitudes(new_alts)
            arrived = settle(40)
            got = [fleet.position(i)[2] for i in range(fleet.count)]
            worst_alt = max(abs(a - b) for a, b in zip(got, new_alts))
            record("altitude layers", arrived and worst_alt < 0.7, "altitudes " + ", ".join(f"{a:.1f}" for a in got) + " m")

            # ---- orbit a point ("circle the building") -------------------------------------
            cn, ce = fleet.position(0)[0] + 35.0, fleet.position(0)[1] + 10.0
            radius = 20.0
            print(f"\nOrbit: one lap, radius {radius:g} m, round a point 35 m north of drone 1 ...", flush=True)
            orbit = Orbit((cn, ce), radius=radius, speed=2.5, laps=1.0, clockwise=True)
            fleet.set_behavior(orbit)
            radius_err = 0.0
            spacing_err = 0.0
            look_err = 0.0
            end = time.monotonic() + 180
            while time.monotonic() < end and not orbit.finished():
                watch.sample()
                if orbit.phase == "orbiting" and orbit.turned > 0.5:
                    bearings = []
                    for i in range(fleet.count):
                        n, e, _ = fleet.position(i)
                        radius_err = max(radius_err, abs(geo.distance(n, e, cn, ce) - radius))
                        bearings.append(math.degrees(math.atan2(e - ce, n - cn)) % 360.0)
                        want = geo.bearing_deg(n, e, cn, ce)
                        look_err = max(look_err, abs(geo.wrap_180(fleet.links[i].state.heading - want)))
                    for i in range(fleet.count):
                        sep = (bearings[(i + 1) % fleet.count] - bearings[i]) % 360.0
                        spacing_err = max(spacing_err, abs(sep - 360.0 / fleet.count))
                time.sleep(0.1)
            record(
                "orbit",
                orbit.finished() and radius_err < 2.0 and spacing_err < 12.0,
                f"{orbit.laps_done():.2f} laps, worst radius error {radius_err:.2f} m, "
                f"worst spacing error {spacing_err:.1f} deg, worst nose-to-centre error {look_err:.0f} deg",
            )

        # ---- home and land ---------------------------------------------------------------
        print("\nGoing home ...", flush=True)
        home = GoHome()
        fleet.set_behavior(home)
        end = time.monotonic() + 120
        while time.monotonic() < end and not home.finished():
            watch.sample()
            time.sleep(0.1)
        wait(2.0)
        off = max(geo.distance(*fleet.position(i)[:2], *fleet.home[i]) for i in range(fleet.count))
        record("go home", home.finished(), f"worst distance from own takeoff point {off:.2f} m")

        print("\nLanding ...", flush=True)
        ok, msg = fleet.land()
        time.sleep(1.0)
        off = max(geo.distance(*fleet.position(i)[:2], *fleet.home[i]) for i in range(fleet.count))
        record("land", ok and off < 1.5, f"{msg} Worst distance from own takeoff point on the ground: {off:.2f} m")

        # ---- safety summary ----------------------------------------------------------------
        stops = [e for e in fleet.events if "SAFETY" in e]
        record(
            "separation",
            not stops and watch.min_3d >= 2.0,
            f"closest any two airborne drones came: {watch.min_3d:.1f} m; safety stops: {len(stops)}",
        )
        record(
            "control loop timing",
            fleet.worst_tick_s < 0.05,
            f"{fleet.tick_count} ticks, slowest {fleet.worst_tick_s * 1000:.1f} ms (budget 50 ms)",
        )
    except KeyboardInterrupt:
        print("\nInterrupted: landing.", flush=True)
        fleet.land()
    finally:
        if any(link.state.armed for link in fleet.links):
            fleet.land()
        fleet.close()

    failed = [r for r in results if not r[1]]
    print(f"\n{len(results) - len(failed)} of {len(results)} checks passed.")
    for step, _, detail in failed:
        print(f"  FAILED {step}: {detail}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
