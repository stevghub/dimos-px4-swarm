#!/usr/bin/env python3
"""Flight test for a lost drone. Needs a three-drone simulator started by scripts/sim_sih.sh
or scripts/sim_gazebo.sh on THIS machine, because the test kills one PX4 instance.

    python tests/flight/lost_link.py

It puts the swarm in a formation, starts it moving, then kills drone 3's
autopilot process in mid-flight. The fleet must notice within a few seconds,
freeze the other two where they are, say which drone was lost, and still be
able to land the two it can reach.

Restart the simulator afterwards: it is one drone short.
"""
from __future__ import annotations

import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from dimos_swarm import Fleet
from dimos_swarm.behaviors import Formation

VICTIM = 2   # 0-based: drone 3, PX4 instance 2


def main() -> int:
    fleet = Fleet()
    ok, msg = fleet.connect()
    print(msg)
    if not ok:
        return 1
    failures = 0
    try:
        ok, msg = fleet.takeoff()
        if not ok:
            print("takeoff failed:", msg)
            return 1
        formation = Formation("line", 8.0)
        fleet.set_behavior(formation)
        fleet.wait_until_settled(60)
        formation.move_by(60.0, 0.0)          # a long move, so the loss happens while travelling
        time.sleep(4.0)

        print(f"\nKilling drone {VICTIM + 1}'s autopilot (PX4 instance {VICTIM}) ...")
        subprocess.run(["pkill", "-9", "-f", f"bin/px4 -i {VICTIM}"], check=False)
        killed_at = time.monotonic()

        noticed_after = None
        while time.monotonic() - killed_at < 10.0:
            if any("SAFETY" in e and f"drone {VICTIM + 1}" in e for e in fleet.events):
                noticed_after = time.monotonic() - killed_at
                break
            time.sleep(0.05)
        good = noticed_after is not None and noticed_after < 4.0
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  loss noticed: "
              + (f"after {noticed_after:.1f} s" if noticed_after is not None else "never"))
        print("  event:", fleet.events[-1] if fleet.events else "(none)")

        # The survivors must come to rest and stay put.
        time.sleep(6.0)
        before = [fleet.position(i) for i in range(fleet.count) if i != VICTIM]
        time.sleep(4.0)
        after = [fleet.position(i) for i in range(fleet.count) if i != VICTIM]
        drift = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(before, after))
        airborne = all(fleet.links[i].state.armed and fleet.position(i)[2] > 5.0
                       for i in range(fleet.count) if i != VICTIM)
        good = drift < 0.5 and airborne
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  the other drones are holding: still airborne {airborne}, "
              f"moved {drift:.2f} m in 4 s")

        ok, msg = fleet.land()
        survivors_down = not any(fleet.links[i].state.armed for i in range(fleet.count) if i != VICTIM)
        good = survivors_down and f"drone {VICTIM + 1}: link lost" in msg
        failures += 0 if good else 1
        print(f"  {'PASS' if good else 'FAIL'}  landing: reachable drones down {survivors_down}; report: {msg}")
    finally:
        fleet.close()
    print(f"\n{'All checks passed.' if failures == 0 else str(failures) + ' check(s) failed.'}")
    print("Restart the simulator before flying again: it is one drone short.")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
