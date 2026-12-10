#!/usr/bin/env python3
"""Fly the swarm round the tallest building of a Gazebo world and check every moment of it against the buildings.

    python scripts/world_flight.py                  world swarm_city, three drones, one lap round tower_a
    python scripts/world_flight.py --world NAME     another file from worlds/

Run it with a three-drone simulator up (scripts/sim_gazebo.sh, or scripts/sim_sih.sh while Gazebo is not
installed). The flight follows the swarm's simulation rule: it climbs to the world's tallest height + 5 m
before it goes anywhere, then circles the biggest box, then goes home and lands. Every position the drones
report, a few times a second, is checked against the world's buildings.

Honest limit: on PX4's own SIH simulator the buildings are not there to be hit, so a PASS shows the swarm's
real flown track (with its real tracking error) keeps clear of where the buildings are. In Gazebo the same run
also shows the drones are not stopped by them.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from dimos_swarm import Fleet, default_connections, gazebo_world  # noqa: E402
from dimos_swarm.behaviors import GoHome, Orbit  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", default="swarm_city")
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--radius", type=float, default=25.0)
    parser.add_argument("--speed", type=float, default=2.5)
    args = parser.parse_args()

    world = gazebo_world.load(args.world)
    box = max((o for o in world.obstacles if o.kind == "box"), key=lambda o: o.height)
    floor = world.tallest_height() + gazebo_world.CLEARANCE_M
    layers = [floor + 3.0 * i for i in range(args.count)]
    print(world.tallest_text())
    print(f"Layers {', '.join(f'{a:g}' for a in layers)} m. Circling '{box.name}' ({box.height:g} m) at radius {args.radius:g} m.")

    fleet = Fleet(default_connections(args.count))
    ok, msg = fleet.connect()
    print(f"connect: {msg}")
    if not ok:
        return 1

    samples: list[tuple[float, float, float, int]] = []
    stop = threading.Event()

    def sampler() -> None:
        while not stop.is_set():
            for i in range(fleet.count):
                n, e, a = fleet.position(i)
                samples.append((n, e, a, i + 1))
            time.sleep(0.2)

    thread = threading.Thread(target=sampler, daemon=True)
    thread.start()
    results: list[tuple[str, bool, str]] = []
    try:
        ok, msg = fleet.takeoff(layers, timeout=240.0)
        results.append(("takeoff to the layers above the tallest thing", ok, msg))
        if ok:
            orbit = Orbit((box.north, box.east), radius=args.radius, speed=args.speed, laps=1.0)
            fleet.set_behavior(orbit)
            end = time.monotonic() + 420
            while time.monotonic() < end and not orbit.finished():
                time.sleep(0.5)
            results.append(("one lap round " + box.name, orbit.finished(), f"{orbit.laps_done():.2f} laps"))
            fleet.set_behavior(GoHome())
            end = time.monotonic() + 240
            while time.monotonic() < end and not fleet.settled():
                time.sleep(0.5)
        ok, msg = fleet.land(timeout=180.0)
        results.append(("land", ok, msg))
    finally:
        stop.set()
        thread.join(timeout=2.0)

    flying = [s for s in samples if s[2] > 2.0]                      # on the ground is not a flight
    bad = [(s, world.point_problem(s[0], s[1], s[2])) for s in flying]
    bad = [(s, why) for s, why in bad if why]
    nearest = min((o.horizontal_distance(s[0], s[1]) for s in flying for o in world.obstacles if s[2] < o.height + 10.0),
                  default=math.inf)
    lowest = min((s[2] for s in flying), default=math.nan)
    results.append((
        "the flown track clears every building",
        bool(flying) and not bad,
        f"{len(flying)} positions checked, {len(bad)} too close, lowest {lowest:.1f} m in the air, "
        f"nearest wall {nearest:.1f} m away at a height that mattered",
    ))
    for s, why in bad[:5]:
        print(f"  drone {s[3]} at north {s[0]:.1f}, east {s[1]:.1f}, {s[2]:.1f} m: {why}")
    print()
    for step, ok, detail in results:
        print(f"  {'PASS' if ok else 'FAIL'}  {step}: {detail}")
    return 0 if all(ok for _, ok, _ in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
