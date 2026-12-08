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
        print("\nTakeoff to " + " / ".join(f"{a:g}" for a in fleet.altitudes) + " m ...", flush=True)
        ok, msg = fleet.takeoff()
        alts = ", ".join(f"{fleet.position(i)[2]:.1f}" for i in range(fleet.count))
        record("takeoff to altitude layers", ok, f"{msg} Altitudes: {alts} m")
        if not ok:
            return 1

        # ---- GPS: does every drone report a real fix? ---------------------------------
        wait(1.5)   # the fix-quality message arrives once a second
        fixes = ", ".join(
            f"drone {i + 1} {link.state.gps_fix_name}"
            + (f" ({link.state.satellites} sats)" if link.state.satellites >= 0 else "")
            for i, link in enumerate(fleet.links)
        )
        record("GPS fix", all(link.state.gps_fix >= 3 for link in fleet.links), fixes)
        print(fleet.gps_text(), flush=True)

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

            # ---- fly the formation to a GPS coordinate -------------------------------------
            centre_north, centre_east = formation.center
            goal_lat, goal_lon = fleet.to_lat_lon(centre_north + 25.0, centre_east - 15.0)
            print(f"\nFlying the formation to GPS {geo.format_lat_lon(goal_lat, goal_lon)} ...", flush=True)
            fleet.go_to_gps(goal_lat, goal_lon)
            end = time.monotonic() + 60
            time.sleep(1.0)
            while time.monotonic() < end and not (
                fleet.settled() and geo.distance(*formation.center, *formation.center_goal) < 0.1
            ):
                watch.sample()
                time.sleep(0.1)
            wait(2.0)
            # Judge it purely from what the drones' GPS says, not from our own bookkeeping.
            reported = [fleet.gps(i) for i in range(fleet.count)]
            mean_lat = sum(g[0] for g in reported) / fleet.count
            mean_lon = sum(g[1] for g in reported) / fleet.count
            miss = geo.distance(*geo.to_north_east(mean_lat, mean_lon, goal_lat, goal_lon), 0.0, 0.0)
            record(
                "go to a GPS coordinate",
                miss < 1.0,
                f"formation centre by GPS {geo.format_lat_lon(mean_lat, mean_lon)}, {miss:.2f} m from the target",
            )

            # ---- follow the leader ---------------------------------------------------
            print("\nFollow the leader: drone 1 leads 40 m north, then 40 m east ...", flush=True)
            follow = FollowLeader(leader=0, gap=args.spacing, speed=2.0)
            fleet.set_behavior(follow)
            settle(30)
            leader_path: list[tuple[float, float]] = []   # where the leader has really been
            path_length = [0.0]
            off_path: list[float] = []        # how far each follower is from that path, once they have caught up
            off_where: list[tuple[int, float]] = []   # which follower, and how far the leader had flown, for each
            locked_on: set[int] = set()        # followers that have reached their place on the path at least once
            corner_miss: list[float] = []     # how close each follower came to the corner the leader turned at
            start_n, start_e, _ = fleet.position(0)
            corner = (start_n + 40.0, start_e)

            def distance_to_path(n: float, e: float) -> float:
                best = math.inf
                for (n1, e1), (n2, e2) in zip(leader_path, leader_path[1:]):
                    seg_n, seg_e = n2 - n1, e2 - e1
                    length2 = seg_n * seg_n + seg_e * seg_e
                    t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, ((n - n1) * seg_n + (e - e1) * seg_e) / length2))
                    best = min(best, math.hypot(n - (n1 + t * seg_n), e - (e1 + t * seg_e)))
                return best

            def on_the_path() -> None:
                ln, le, _ = fleet.position(0)
                if not leader_path or math.hypot(ln - leader_path[-1][0], le - leader_path[-1][1]) >= 0.5:
                    if leader_path:
                        path_length[0] += math.hypot(ln - leader_path[-1][0], le - leader_path[-1][1])
                    leader_path.append((ln, le))
                if math.hypot(*fleet.velocity(0)) < 1.0:
                    return   # judge only while the leader is under way
                targets = fleet.current_targets()
                for i in range(1, fleet.count):
                    n, e, _ = fleet.position(i)
                    # A follower is judged only once it has reached its own place on the path. Before
                    # that it is still flying to it, which is catching up and not a tracking error.
                    # ... and only once the leader has flown further than this follower trails it by, because
                    # until then the follower's place is on the straight line behind the start, not on the path.
                    if path_length[0] < follow.slot(i)[0] + 2.0:
                        continue
                    if i not in locked_on:
                        if targets and math.hypot(n - targets[i].north, e - targets[i].east) < 1.5:
                            locked_on.add(i)
                        else:
                            continue
                    off_path.append(distance_to_path(n, e))
                    off_where.append((i + 1, path_length[0]))
                    if le > start_e + 0.5 or ln > start_n + 30.0:   # in the last stretch before and after the corner
                        corner_miss.append(math.hypot(n - corner[0], e - corner[1]))

            follow.lead_by(40.0, 0.0)
            wait(24.0, on_the_path)
            follow.lead_by(0.0, 40.0)
            wait(26.0, on_the_path)
            settle(30)
            worst_off = max(off_path) if off_path else float("nan")
            mean_off = sum(off_path) / len(off_path) if off_path else float("nan")
            ln, le, _ = fleet.position(0)
            behind = all(fleet.position(i)[1] < le - 2.0 for i in range(1, fleet.count))  # leader went east last
            record(
                "follow the leader: same path",
                bool(off_path) and worst_off < 2.0 and behind,
                f"distance from the leader's flown path: mean {mean_off:.2f} m, worst {worst_off:.2f} m"
                + (f" (drone {off_where[off_path.index(worst_off)][0]}, leader {off_where[off_path.index(worst_off)][1]:.0f} m along)" if off_path else "")
                + f"; followers trail behind: {behind}",
            )
            nearest = min(corner_miss) if corner_miss else float("nan")
            record(
                "follow the leader: through the corner",
                bool(corner_miss) and nearest < 1.0,
                f"closest a follower came to the corner the leader turned at: {nearest:.2f} m",
            )

            # Change where the followers sit while they follow: a vee behind the leader, drone 2 left, drone 3 right.
            follow.set_layout("vee", args.spacing)
            follow.lead_by(0.0, 20.0)
            wait(14.0)
            settle(40)
            ln, le, _ = fleet.position(0)
            sideways = [fleet.position(i)[0] - ln for i in range(1, fleet.count)]   # heading east: left is north
            want = args.spacing * math.sqrt(0.5)
            vee_ok = (
                fleet.count == 3
                and abs(sideways[0] - want) < 2.0
                and abs(sideways[1] + want) < 2.0
                and all(fleet.position(i)[1] < le - 2.0 for i in range(1, fleet.count))
            ) if fleet.count == 3 else True
            record(
                "follow the leader: vee layout",
                vee_ok,
                "sideways offsets (left +, right -) " + ", ".join(f"{x:+.1f}" for x in sideways) + f" m, wanted +/-{want:.1f}",
            )

            # ---- change the altitude layers --------------------------------------------
            # Reverse the stack: the lowest drone becomes the highest.
            new_alts = [12.0 + 4.0 * (fleet.count - 1 - i) for i in range(fleet.count)]
            print("\nNew altitude layers: " + " / ".join(f"{a:g}" for a in new_alts) + " m ...", flush=True)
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
        t_home = time.monotonic()
        next_note = 0.0
        while time.monotonic() < end and not home.finished():
            watch.sample()
            if os.environ.get("SWARM_DEMO_TRACE") and time.monotonic() - t_home >= next_note:
                next_note += 5.0
                print(f"    t={time.monotonic() - t_home:5.1f}s  " + "  ".join(
                    f"d{i + 1} ref {geo.distance(fleet.refs[i].north, fleet.refs[i].east, *fleet.home[i]):6.1f} "
                    f"act {geo.distance(*fleet.position(i)[:2], *fleet.home[i]):6.1f} alt {fleet.position(i)[2]:.1f}"
                    for i in range(fleet.count)), flush=True)
            time.sleep(0.1)
        took = time.monotonic() - t_home
        wait(2.0)
        off = max(geo.distance(*fleet.position(i)[:2], *fleet.home[i]) for i in range(fleet.count))
        record(
            "go home",
            home.finished() and off < 0.8,
            f"all drones stopped over their own takeoff points after {took:.0f} s; worst distance {off:.2f} m",
        )
        if not home.finished():
            # Say exactly who is where, so a failure here can be understood from the log alone.
            for i in range(fleet.count):
                north, east, alt = fleet.position(i)
                ref = fleet.refs[i]
                print(
                    f"    drone {i + 1}: home ({fleet.home[i][0]:+.2f}, {fleet.home[i][1]:+.2f})  "
                    f"reference ({ref.north:+.2f}, {ref.east:+.2f})  actual ({north:+.2f}, {east:+.2f}) at {alt:.1f} m  "
                    f"mode {fleet.links[i].state.mode_name}  armed {fleet.links[i].state.armed}  "
                    f"streaming {ref.streaming}",
                    flush=True,
                )
            print("    behaviour:", fleet.behavior.describe() if fleet.behavior else None, "| events:", fleet.events[-2:], flush=True)
            hold_s = float(os.environ.get("SWARM_DEMO_HOLD_ON_FAIL", "0"))
            t_hold = time.monotonic()
            while time.monotonic() - t_hold < hold_s:
                errs = []
                for i in range(fleet.count):
                    north, east, _ = fleet.position(i)
                    errs.append(f"d{i + 1} ({north - fleet.home[i][0]:+.2f}, {east - fleet.home[i][1]:+.2f})")
                print(f"    hold t={time.monotonic() - t_hold:5.1f}s  error north,east: " + "  ".join(errs), flush=True)
                time.sleep(5.0)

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
