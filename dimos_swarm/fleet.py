"""The fleet: several PX4 drones flown as one group.

`Fleet` owns one `Px4Link` per drone and runs a single control loop. On every
tick (20 times a second by default) the loop:

  1. reads telemetry from every drone,
  2. asks the active behaviour where each drone should be,
  3. moves each drone's *reference* toward that target, no faster than the
     speed limits allow,
  4. sends the reference to PX4 as a position setpoint with a velocity hint,
  5. checks that no two airborne drones are too close.

The reference in step 3 is what keeps motion smooth and synchronised. A
behaviour may say "be 40 m north" in one jump; the reference walks there at a
steady speed and PX4 follows the reference. All drones are stepped in the same
tick from the same clock, which is what "moving simultaneously" means here.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

from pymavlink import mavutil

from . import altitude_layers, geo
from .altitude_layers import stacked
from .behaviors.base import Behavior, Hold, Target
from .px4_link import Px4Link


@dataclass
class Reference:
    """Where one drone is currently being told to be."""

    north: float = 0.0
    east: float = 0.0
    alt: float = 0.0
    yaw: float = 0.0
    vel_north: float = 0.0
    vel_east: float = 0.0
    vel_up: float = 0.0
    acc_north: float = 0.0        # how the reference's velocity is changing, m/s^2
    acc_east: float = 0.0
    catch_speed: float = 0.0      # how fast the reference is currently closing on its target
    streaming: bool = False       # are we sending setpoints to this drone?
    on_ground_wait: bool = False  # streaming, but not yet allowed to climb (before arming)


def default_connections(count: int = 3, base_port: int = 14540) -> list[str]:
    """PX4 SITL sends instance N's offboard link to UDP 14540 + N."""
    return [f"udpin:0.0.0.0:{base_port + i}" for i in range(count)]


class Fleet:
    def __init__(
        self,
        connections: list[str] | None = None,
        rate_hz: float = 20.0,
        max_speed: float = 4.0,          # m/s, horizontal limit for every reference
        max_climb: float = 1.5,          # m/s, vertical limit
        max_yaw_rate: float = 60.0,      # deg/s
        min_horizontal: float = 2.0,     # m; closer than this AND within min_vertical = too close
        min_vertical: float = 1.5,       # m
        reaction_time: float = 1.5,      # s; two drones closing fast are stopped this much earlier
        max_accel: float = 1.5,          # m/s^2, how hard a reference speeds up and slows down
    ) -> None:
        self.links = [Px4Link(i, c) for i, c in enumerate(connections or default_connections())]
        self.count = len(self.links)
        self.rate_hz = rate_hz
        self.max_speed = max_speed
        self.max_climb = max_climb
        self.max_yaw_rate = max_yaw_rate
        self.min_horizontal = min_horizontal
        self.min_vertical = min_vertical
        self.reaction_time = reaction_time
        self.max_accel = max_accel

        self.origin: tuple[float, float] | None = None   # (lat, lon) of the shared frame
        self.home: list[tuple[float, float]] = [(0.0, 0.0)] * self.count  # each drone's start, north/east
        self.altitudes: list[float] = stacked(10.0, 3.0, self.count)      # altitude layer per drone
        self.floor_m = 0.0               # lowest height the swarm may use: above the tallest thing around
        self.refs = [Reference() for _ in range(self.count)]
        self.behavior: Behavior | None = None
        self.events: list[str] = []      # things worth telling the user (safety stops, lost links)

        self._lock = threading.RLock()
        self._running = False
        self._thread: threading.Thread | None = None
        self._last_targets: list[Target] = []
        self._plan_serial = 0            # bumped by every command; a slow multi-step plan stops when it moves
        self.tick_count = 0
        self.worst_tick_s = 0.0

    # ---- connecting --------------------------------------------------------

    def connect(self, timeout: float = 30.0) -> tuple[bool, str]:
        """Connect to every drone, fix the shared origin, start the control loop."""
        results: list[bool] = [False] * self.count

        def _connect(i: int) -> None:
            results[i] = self.links[i].connect(timeout)

        threads = [threading.Thread(target=_connect, args=(i,), daemon=True) for i in range(self.count)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        missing = [self.links[i].name for i, ok in enumerate(results) if not ok]
        if missing:
            ports = ", ".join(self.links[i].connection_string for i, ok in enumerate(results) if not ok)
            return False, f"No heartbeat from {', '.join(missing)} ({ports}). Is the simulator running?"

        self._running = True
        self._thread = threading.Thread(target=self._loop, name="fleet-loop", daemon=True)
        self._thread.start()

        # The shared origin is drone 1's position. Wait until every drone has reported one.
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if all(link.state.lat is not None for link in self.links):
                break
            time.sleep(0.1)
        else:
            return False, "Connected, but not every drone is reporting a GPS position yet."
        with self._lock:
            first = self.links[0].state
            self.origin = (first.lat, first.lon)  # type: ignore[assignment]
            self.home = [self.position(i)[:2] for i in range(self.count)]
        for link in self.links:
            link.request_home()
            # Fix quality and satellite count are not always streamed on this link; ask for them.
            link.request_message(mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 1.0)
        ids = ", ".join(f"{link.name} = system {link.target_system}" for link in self.links)
        return True, f"Connected to {self.count} drones ({ids})."

    def close(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        for link in self.links:
            link.close()

    # ---- reading the fleet --------------------------------------------------

    def position(self, i: int) -> tuple[float, float, float]:
        """Where drone `i` really is: (north, east, altitude) in the shared frame."""
        s = self.links[i].state
        if self.origin is None or s.lat is None or s.lon is None:
            return 0.0, 0.0, s.rel_alt
        north, east = geo.to_north_east(s.lat, s.lon, self.origin[0], self.origin[1])
        return north, east, s.rel_alt

    def gps(self, i: int) -> tuple[float, float, float | None] | None:
        """Drone `i`'s GPS location: (latitude, longitude, metres above sea level), or None before a fix."""
        s = self.links[i].state
        if s.lat is None or s.lon is None:
            return None
        return s.lat, s.lon, s.amsl_alt

    def to_north_east(self, lat: float, lon: float) -> tuple[float, float]:
        """A GPS coordinate -> metres north and east of the swarm origin."""
        if self.origin is None:
            raise RuntimeError("The swarm origin is not set yet (not connected).")
        return geo.to_north_east(lat, lon, self.origin[0], self.origin[1])

    def to_lat_lon(self, north: float, east: float) -> tuple[float, float]:
        """Metres north and east of the swarm origin -> a GPS coordinate."""
        if self.origin is None:
            raise RuntimeError("The swarm origin is not set yet (not connected).")
        return geo.to_lat_lon(north, east, self.origin[0], self.origin[1])

    def center(self) -> tuple[float, float]:
        """The middle of the group, north/east, from where the drones really are."""
        points = [self.position(i)[:2] for i in range(self.count)]
        return sum(p[0] for p in points) / self.count, sum(p[1] for p in points) / self.count

    def velocity(self, i: int) -> tuple[float, float]:
        s = self.links[i].state
        return s.vel_north, s.vel_east

    def airborne(self, i: int) -> bool:
        s = self.links[i].state
        return s.armed and s.rel_alt > 1.0

    def closest_pair(self) -> tuple[int, int, float, float] | None:
        """(i, j, horizontal metres, vertical metres) for the two airborne drones nearest each other."""
        best: tuple[int, int, float, float] | None = None
        for i in range(self.count):
            for j in range(i + 1, self.count):
                if not (self.airborne(i) and self.airborne(j)):
                    continue
                ni, ei, ai = self.position(i)
                nj, ej, aj = self.position(j)
                h, v = math.hypot(ni - nj, ei - ej), abs(ai - aj)
                if best is None or math.hypot(h, v) < math.hypot(best[2], best[3]):
                    best = (i, j, h, v)
        return best

    def _conflict(self) -> tuple[int, int, float, float, float] | None:
        """Two airborne drones on the same altitude layer that are too close, or about to be.

        "About to be" uses their closing speed: drones approaching each other
        at 4 m/s are stopped `reaction_time` seconds of travel earlier than
        drones that are drifting together slowly.
        Returns (i, j, horizontal m, vertical m, closing m/s) or None.
        """
        for i in range(self.count):
            for j in range(i + 1, self.count):
                if not (self.airborne(i) and self.airborne(j)):
                    continue
                ni, ei, ai = self.position(i)
                nj, ej, aj = self.position(j)
                h, v = math.hypot(ni - nj, ei - ej), abs(ai - aj)
                if v >= self.min_vertical:
                    continue
                closing = 0.0
                if h > 0.01:
                    vi, vj = self.velocity(i), self.velocity(j)
                    # Rate at which the horizontal gap is shrinking (positive = getting closer).
                    closing = -((ni - nj) * (vi[0] - vj[0]) + (ei - ej) * (vi[1] - vj[1])) / h
                if h < self.min_horizontal + max(0.0, closing) * self.reaction_time:
                    return i, j, h, v, closing
        return None

    def settled(self, horizontal: float = 0.5, vertical: float = 0.5, yaw: float = 15.0) -> bool:
        """True when every drone has stopped being moved and is sitting on its target.

        Three things must hold for each drone: its reference has finished walking
        to the target, the target and the drone are both at rest, and the drone
        is within tolerance of the target.
        """
        with self._lock:
            targets = list(self._last_targets)
            refs = [(r.north, r.east, r.alt) for r in self.refs]
            moving = self.behavior is not None and not self.behavior.at_rest()
        if not targets or moving:
            return False
        for i, tgt in enumerate(targets):
            ref_north, ref_east, ref_alt = refs[i]
            if math.hypot(tgt.north - ref_north, tgt.east - ref_east) > 0.2 or abs(tgt.alt - ref_alt) > 0.2:
                return False
            # A target that is itself travelling (a formation in transit, an orbit) is not "arrived",
            # and neither is a drone that is still coasting.
            if math.hypot(tgt.vel_north, tgt.vel_east) > 0.3 or math.hypot(*self.velocity(i)) > 0.4:
                return False
            north, east, alt = self.position(i)
            if math.hypot(tgt.north - north, tgt.east - east) > horizontal or abs(tgt.alt - alt) > vertical:
                return False
            if tgt.yaw is not None and abs(geo.wrap_180(tgt.yaw - self.links[i].state.heading)) > yaw:
                return False
        return True

    def wait_until_settled(self, timeout: float = 45.0, horizontal: float = 0.5, vertical: float = 0.5) -> bool:
        """Block until every drone is at its target (or the behaviour finished), or time runs out."""
        deadline = time.monotonic() + timeout
        time.sleep(2.0 / self.rate_hz)  # let the loop pick up a behaviour that was just set
        while time.monotonic() < deadline:
            if self.settled(horizontal, vertical):
                return True
            time.sleep(0.1)
        return False

    def activity(self) -> str:
        """One line on what the fleet is doing right now."""
        if self.behavior is not None:
            return self.behavior.describe()
        if any(self.airborne(i) for i in range(self.count)):
            return "landing"   # no behaviour, but not down yet: PX4 is bringing them in
        return "none (on the ground)"

    def status_text(self) -> str:
        lines = []
        for i, link in enumerate(self.links):
            s = link.state
            north, east, alt = self.position(i)
            battery = f", battery {s.battery_pct}%" if s.battery_pct >= 0 else ""
            where = f", GPS {geo.format_lat_lon(s.lat, s.lon)}" if s.lat is not None and s.lon is not None else ""
            lines.append(
                f"{link.name}: {north:+.1f} m north, {east:+.1f} m east, altitude {alt:.1f} m, "
                f"heading {s.heading:.0f}, mode {s.mode_name}, {'armed' if s.armed else 'disarmed'}{battery}{where}"
            )
        pair = self.closest_pair()
        if pair is not None:
            i, j, h, v = pair
            lines.append(f"closest pair: drones {i + 1} and {j + 1}, {h:.1f} m apart horizontally, {v:.1f} m vertically")
        lines.append(f"behaviour: {self.activity()}")
        lines.append("altitude layers: " + ", ".join(f"{a:g} m" for a in self.altitudes))
        if self.events:
            lines.append("recent events: " + " | ".join(self.events[-3:]))
        return "\n".join(lines)

    def gps_text(self) -> str:
        """Every drone's GPS location and how good its fix is, plus the swarm origin and centre."""
        lines = []
        for i, link in enumerate(self.links):
            s = link.state
            if s.lat is None or s.lon is None:
                lines.append(f"{link.name}: no GPS position yet")
                continue
            parts = [f"{link.name}: {geo.format_lat_lon(s.lat, s.lon)}"]
            if s.amsl_alt is not None:
                parts.append(f"{s.amsl_alt:.1f} m above sea level ({s.rel_alt:.1f} m above takeoff)")
            fix = s.gps_fix_name
            if s.satellites >= 0:
                fix += f", {s.satellites} satellites"
            if s.gps_accuracy is not None:
                fix += f", accuracy about {s.gps_accuracy:.1f} m"
            parts.append(f"fix: {fix}")
            if self.origin is not None:
                north, east, _ = self.position(i)
                home_north, home_east = self.home[i]
                dist = geo.distance(north, east, home_north, home_east)
                if dist >= 1.0:
                    parts.append(
                        f"{dist:.0f} m from its takeoff point, bearing {geo.bearing_deg(home_north, home_east, north, east):.0f}"
                    )
                else:
                    parts.append("at its takeoff point")
            lines.append("; ".join(parts))
        if self.origin is not None:
            lines.append(f"swarm origin (drone 1's start): {geo.format_lat_lon(*self.origin)}")
            lines.append(f"swarm centre now: {geo.format_lat_lon(*self.to_lat_lon(*self.center()))}")
        return "\n".join(lines)

    # ---- changing what the fleet does ----------------------------------------

    def current_targets(self) -> list[Target]:
        """Where each drone is being told to be right now (empty when nothing is flying). For tests and displays."""
        with self._lock:
            return list(self._last_targets)

    def set_behavior(self, behavior: Behavior) -> None:
        """Switch to a new behaviour. This is a command from the user, so it also ends any plan still under way.

        If drones are at one height (a level formation) and the new behaviour moves them along
        paths that can cross, they are first given separate heights again: at one height, crossing
        paths are a collision, not a fly-over.
        """
        with self._lock:
            self._plan_serial += 1
            if not isinstance(behavior, Hold) and altitude_layers.shares_height(self.altitudes):
                self.altitudes = altitude_layers.spread(self.altitudes, floor=self.floor_m)
                self._event(
                    "Drones were at one height; moved them to separate heights "
                    f"({', '.join(f'{a:.0f}' for a in self.altitudes)} m) before changing what they do."
                )
            self._apply_behavior(behavior)

    def _apply_behavior(self, behavior: Behavior) -> None:
        with self._lock:
            behavior.start(self)
            self.behavior = behavior
            self._last_targets = behavior.targets(self, 0.0)

    def level_blocker(self, altitudes: list[float]) -> str | None:
        """Why these heights cannot be set right now, or None.

        Drones at one height are only safe while they keep a rigid shape: a formation that has
        arrived, an orbit once everyone is on the circle, or just hovering. While they are
        still flying to their places, or following a path, their routes can cross and at one
        height that is a collision.
        """
        from .behaviors.formation import Formation
        from .behaviors.orbit import Orbit

        if not altitude_layers.shares_height(altitudes):
            return None
        with self._lock:
            behavior = self.behavior
            if isinstance(behavior, Orbit):
                if behavior.phase == "joining":
                    return "the drones are still flying to the circle; wait until they are all on it"
                return None
            if isinstance(behavior, Formation):
                if self.settled(horizontal=1.0):
                    return None
                return "the formation is still moving into place; wait until it has arrived"
            if isinstance(behavior, Hold) and not getattr(behavior, "safety", False):
                return None
        return "drones can only share a height in a formation that has arrived, an orbit, or a hover"

    def form(self, formation: Behavior, level: bool, altitude: float | None = None) -> str:
        """Start a formation, stacked (own heights) or level (one height), without holding the caller up.

        Level needs care: drones fly straight to their new places, and at one height crossing
        paths collide. So a level formation is built in steps, on a background thread:
          1. if drones are at one height now, give them separate heights;
          2. fly the shape, still at separate heights;
          3. once everyone has arrived, bring them all to the one height.
        Any new command in the meantime cancels the steps that have not happened yet.
        """
        with self._lock:
            self._plan_serial += 1
            serial = self._plan_serial
            needs_spread = altitude_layers.shares_height(self.altitudes)
            target = float(altitude) if altitude else sum(self.altitudes) / self.count
            if not level and not needs_spread:
                self._apply_behavior(formation)
                return "stacked"
        threading.Thread(
            target=self._form_steps, args=(serial, formation, level, target, needs_spread), name="fleet-form", daemon=True
        ).start()
        return "level" if level else "stacked"

    def form_upright(self, formation: Behavior, final_altitudes: list[float]) -> str:
        """Start a formation that stands upright in one vertical plane, without holding the caller up.

        The same care as a level formation, because the drones that end at one height (the base of a
        triangle) must not meet on the way: separate heights first, fly the shape, and only when
        everyone has arrived go to the final heights, which is straight up or down from each place.
        """
        with self._lock:
            self._plan_serial += 1
            serial = self._plan_serial
            needs_spread = altitude_layers.shares_height(self.altitudes)
        threading.Thread(
            target=self._form_steps, args=(serial, formation, True, 0.0, needs_spread, list(final_altitudes)),
            name="fleet-form-upright", daemon=True,
        ).start()
        return "upright"

    def _form_steps(self, serial: int, formation: Behavior, level: bool, target: float, spread_first: bool,
                    final: list[float] | None = None) -> None:
        try:
            if spread_first:
                with self._lock:
                    if self._plan_serial != serial:
                        return
                    self.altitudes = altitude_layers.spread(self.altitudes, floor=self.floor_m)
                if not self._wait_plan(serial, self._at_layers, 20.0):
                    return
            with self._lock:
                if self._plan_serial != serial:
                    return
                self._apply_behavior(formation)
            if not level:
                return
            if not self._wait_plan(serial, lambda: self.settled(horizontal=1.0), 90.0):
                return
            with self._lock:
                if self._plan_serial != serial:
                    return
                self.altitudes = list(final) if final is not None else [target] * self.count
            if final is not None:
                self._event("Formation arrived; standing it upright at heights " + ", ".join(f"{a:.1f}" for a in final) + " m.")
            else:
                self._event(f"Formation arrived; bringing all drones to one height, {target:.0f} m.")
        except Exception as exc:  # a plan must never take the control loop with it
            self._event(f"formation plan error: {exc!r}")

    def climb_then(self, altitudes: list[float], behavior: Behavior) -> None:
        """Go to these heights first and start `behavior` once every drone is there, without holding the caller up.

        For circling a building: the circle's first leg may pass over the roof, so the climb comes first.
        A new command given while climbing cancels the start of `behavior`.
        """
        with self._lock:
            self.set_altitudes(altitudes)      # a user-level command: bumps the plan counter
            serial = self._plan_serial
        threading.Thread(target=self._climb_steps, args=(serial, behavior), name="fleet-climb", daemon=True).start()

    def _climb_steps(self, serial: int, behavior: Behavior) -> None:
        try:
            if not self._wait_plan(serial, self._at_layers, 90.0):
                return
            with self._lock:
                if self._plan_serial != serial:
                    return
                self._apply_behavior(behavior)
        except Exception as exc:
            self._event(f"climb plan error: {exc!r}")

    def _at_layers(self) -> bool:
        return all(abs(self.position(i)[2] - self.altitudes[i]) < 0.7 for i in range(self.count))

    def _wait_plan(self, serial: int, done, timeout: float) -> bool:  # type: ignore[no-untyped-def]
        """Wait for `done()`. False if a newer command arrived or time ran out."""
        deadline = time.monotonic() + timeout
        time.sleep(2.0 / self.rate_hz)
        while time.monotonic() < deadline:
            if self._plan_serial != serial:
                return False
            if done():
                return True
            time.sleep(0.1)
        return False

    def go_to(self, north: float, east: float) -> str:
        """Send the group to a point in the shared frame. Returns a short description of what moves.

        In a formation the formation's centre goes there. In follow-the-leader
        the leader goes there and the rest trail. Doing anything else (holding,
        orbiting), the drones first form a vee where they are, then go.
        """
        from .behaviors.follow_leader import FollowLeader
        from .behaviors.formation import Formation

        with self._lock:
            behavior = self.behavior
            if isinstance(behavior, FollowLeader):
                behavior.lead_to(north, east)
                return f"drone {behavior.leader + 1} leading the others"
            if not isinstance(behavior, Formation):
                behavior = Formation("vee", 6.0, heading=geo.bearing_deg(*self.center(), north, east))
                self.set_behavior(behavior)
            behavior.move_to(north, east)
            return f"the '{behavior.shape}' formation"

    def go_to_gps(self, lat: float, lon: float) -> str:
        """Send the group to a GPS coordinate."""
        return self.go_to(*self.to_north_east(lat, lon))

    def set_altitudes(self, altitudes: list[float]) -> None:
        with self._lock:
            self._plan_serial += 1   # a height command from the user ends any formation plan under way
            self.altitudes = list(altitudes)

    def flying(self) -> bool:
        return any(ref.streaming for ref in self.refs)

    def takeoff(self, altitudes: list[float] | None = None, timeout: float = 60.0) -> tuple[bool, str]:
        """Arm every drone and climb each to its own altitude layer."""
        if self.origin is None:
            return False, "Not connected."
        if self.flying():
            return False, "Already flying. Use the behaviours to move, or land first."
        stale = [link.name for link in self.links if link.state.position_age() > 2.0]
        if stale:
            return False, f"No fresh position from {', '.join(stale)}."
        # Everything this swarm does is navigated by GPS, so do not leave the ground without a real fix.
        weak = [f"{link.name} ({link.state.gps_fix_name})" for link in self.links if not link.state.gps_ok]
        if weak:
            return False, f"GPS fix not good enough to fly: {', '.join(weak)}. A 3D fix is needed."
        if altitudes is not None:
            self.set_altitudes(altitudes)

        # 1. Start streaming "stay exactly here" setpoints. PX4 refuses OFFBOARD
        #    mode unless setpoints are already arriving.
        with self._lock:
            for i, ref in enumerate(self.refs):
                north, east, alt = self.position(i)
                ref.north, ref.east, ref.alt = north, east, alt
                ref.yaw = self.links[i].state.heading
                ref.vel_north = ref.vel_east = ref.vel_up = 0.0
                ref.acc_north = ref.acc_east = 0.0
                ref.catch_speed = 0.0
                ref.on_ground_wait = True
                ref.streaming = True
            self.home = [(ref.north, ref.east) for ref in self.refs]
            self.set_behavior(Hold())
        time.sleep(1.5)

        # 2. OFFBOARD mode, then arm, one drone after another.
        for link in self.links:
            ok, why = self._retry(lambda link=link: link.set_mode("OFFBOARD"))
            if ok:
                ok, why = self._retry(link.arm)
            if not ok:
                self._abort_takeoff()
                hint = " Start QGroundControl: PX4 will not arm without a ground station." if "GCS" in why else ""
                return False, f"{link.name}: {why}.{hint}"

        # 3. Let the references climb.
        with self._lock:
            for ref in self.refs:
                ref.on_ground_wait = False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if all(abs(self.position(i)[2] - self.altitudes[i]) < 0.7 for i in range(self.count)):
                return True, "All drones at altitude."
            if not all(link.state.armed for link in self.links):
                self._abort_takeoff()
                return False, "A drone disarmed during the climb."
            time.sleep(0.2)
        return False, "Takeoff timed out before every drone reached its altitude."

    def land(self, timeout: float = 90.0) -> tuple[bool, str]:
        """Land every drone where it is. A drone whose link is dead is reported, not waited for."""
        problems = []
        lost = []
        for i, link in enumerate(self.links):
            if link.state.position_age() > 3.0:
                # Nothing we send will reach it; PX4's own failsafe is what lands this one.
                lost.append(i)
                self.refs[i].streaming = False
                problems.append(f"{link.name}: link lost, could not be commanded")
                continue
            if not link.state.armed:
                self.refs[i].streaming = False
                continue
            ok, why = self._retry(lambda link=link: link.set_mode("LAND"))
            if ok:
                # Only stop the setpoints once PX4 has left OFFBOARD, or it
                # would see "offboard signal lost" and trigger its failsafe.
                self.refs[i].streaming = False
            else:
                problems.append(f"{link.name}: {why}")
        with self._lock:
            self.behavior = None
            self._last_targets = []
        deadline = time.monotonic() + timeout
        reachable = [link for i, link in enumerate(self.links) if i not in lost]
        while time.monotonic() < deadline:
            if not any(link.state.armed for link in reachable):
                break
            time.sleep(0.3)
        else:
            problems.append("landing started, but not every drone has disarmed yet")
        if problems:
            return False, "; ".join(problems)
        return True, "All drones landed and disarmed."

    # ---- the control loop -----------------------------------------------------

    def _loop(self) -> None:
        period = 1.0 / self.rate_hz
        last = time.monotonic()
        next_tick = last
        while self._running:
            now = time.monotonic()
            dt = min(now - last, 0.5)
            last = now
            try:
                self._tick(dt)
            except Exception as exc:  # keep flying the others if one tick goes wrong
                self._event(f"control loop error: {exc!r}")
            self.tick_count += 1
            self.worst_tick_s = max(self.worst_tick_s, time.monotonic() - now)
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()  # we fell behind; do not try to catch up in a burst

    def _tick(self, dt: float) -> None:
        for link in self.links:
            link.poll()
        if self.origin is None:
            return
        with self._lock:
            if self.behavior is not None:
                try:
                    self._last_targets = self.behavior.targets(self, dt)
                except Exception as exc:
                    # A behaviour that fails must not silence the drones or the safety check:
                    # hold where the drones really are and say so once.
                    failed = self.behavior.name
                    stop = Hold(use_actual_position=True)
                    stop.safety = True  # type: ignore[attr-defined]
                    stop.name = "hold (behaviour error)"
                    self._apply_behavior(stop)
                    self._event(f"BEHAVIOUR ERROR in '{failed}': {exc!r}. Holding position.")
            targets = self._last_targets
            for i, ref in enumerate(self.refs):
                if not ref.streaming:
                    continue
                if i < len(targets):
                    self._advance_reference(ref, targets[i], dt)
                lat, lon = geo.to_lat_lon(ref.north, ref.east, self.origin[0], self.origin[1])
                self.links[i].send_setpoint(
                    lat, lon, ref.alt, ref.vel_north, ref.vel_east, -ref.vel_up, ref.yaw, ref.acc_north, ref.acc_east
                )
            self._safety_check()

    def _advance_reference(self, ref: Reference, target: Target, dt: float) -> None:
        """Move one reference toward its target, within the speed and acceleration limits.

        Horizontal motion has two parts:
          1. ride along with the target, if the behaviour says the target is moving;
          2. close whatever gap is left, speeding up gently and slowing down
             before arrival so the drone does not overshoot.
        The braking rule is the one for any stopping distance: from speed v you
        need v*v / (2*a) metres to stop, so at distance d the most you may be
        doing is sqrt(2*a*d).
        """
        if dt <= 0.0:
            return
        if ref.on_ground_wait:
            ref.vel_north = ref.vel_east = ref.vel_up = 0.0
            ref.acc_north = ref.acc_east = 0.0
            ref.catch_speed = 0.0
            return
        old_vel_north, old_vel_east = ref.vel_north, ref.vel_east
        # 1. Ride along with a moving target.
        ride_north, ride_east = target.vel_north, target.vel_east
        ride_speed = math.hypot(ride_north, ride_east)
        if ride_speed > self.max_speed:
            ride_north, ride_east = ride_north / ride_speed * self.max_speed, ride_east / ride_speed * self.max_speed
            ride_speed = self.max_speed
        ref.north += ride_north * dt
        ref.east += ride_east * dt
        # 2. Close the remaining gap.
        d_north, d_east = target.north - ref.north, target.east - ref.east
        dist = math.hypot(d_north, d_east)
        allowed = min(
            max(self.max_speed - ride_speed, 0.5),      # stay inside the overall speed limit
            math.sqrt(2.0 * self.max_accel * dist),     # slow down in time to stop on the target
            ref.catch_speed + self.max_accel * dt,      # do not jump to full speed from rest
        )
        step = min(dist, allowed * dt)
        catch_north = catch_east = 0.0
        if dist > 1e-6:
            ref.north += d_north / dist * step
            ref.east += d_east / dist * step
            catch_north, catch_east = d_north / dist * step / dt, d_east / dist * step / dt
        ref.catch_speed = step / dt
        ref.vel_north, ref.vel_east = ride_north + catch_north, ride_east + catch_east
        # Acceleration is simply how much the velocity changed this tick (capped, so one
        # odd tick cannot ask PX4 for a violent lurch).
        limit = 2.0 * self.max_accel
        ref.acc_north = max(-limit, min(limit, (ref.vel_north - old_vel_north) / dt))
        ref.acc_east = max(-limit, min(limit, (ref.vel_east - old_vel_east) / dt))
        # Vertical, with the same slow-down-before-arrival rule.
        d_alt = target.alt - ref.alt
        climb_rate = min(self.max_climb, math.sqrt(2.0 * 1.0 * abs(d_alt)))
        climb = max(-climb_rate * dt, min(climb_rate * dt, d_alt))
        ref.alt += climb
        ref.vel_up = climb / dt
        # Yaw: turn the short way round, at most max_yaw_rate.
        if target.yaw is not None:
            turn = geo.wrap_180(target.yaw - ref.yaw)
            turn = max(-self.max_yaw_rate * dt, min(self.max_yaw_rate * dt, turn))
            ref.yaw = (ref.yaw + turn) % 360.0

    def _safety_check(self) -> None:
        """Freeze the fleet if two airborne drones get too close or a link goes quiet."""
        if isinstance(self.behavior, Hold) and getattr(self.behavior, "safety", False):
            return  # already stopped; do not stack events
        reason = None
        conflict = self._conflict()
        if conflict is not None:
            i, j, h, v, closing = conflict
            reason = (
                f"drones {i + 1} and {j + 1} are {h:.1f} m apart horizontally and {v:.1f} m vertically"
                + (f", closing at {closing:.1f} m/s" if closing > 0.3 else "")
            )
        for i, link in enumerate(self.links):
            if self.refs[i].streaming and link.state.position_age() > 2.0:
                reason = f"no telemetry from {link.name} for 2 s"
        if reason is not None and self.behavior is not None:
            stop = Hold(use_actual_position=True)
            stop.safety = True  # type: ignore[attr-defined]
            stop.name = "hold (safety stop)"
            self.set_behavior(stop)
            self._event(f"SAFETY STOP: {reason}. Holding position.")

    # ---- small helpers ----------------------------------------------------------

    def _event(self, text: str) -> None:
        self.events.append(f"{time.strftime('%H:%M:%S')} {text}")
        del self.events[:-20]

    @staticmethod
    def _retry(action, attempts: int = 3, pause: float = 1.0) -> tuple[bool, str]:  # type: ignore[no-untyped-def]
        why = ""
        for _ in range(attempts):
            ok, why = action()
            if ok:
                return True, why
            time.sleep(pause)
        return False, why

    def _abort_takeoff(self) -> None:
        for i, link in enumerate(self.links):
            if link.state.armed:
                link.set_mode("LAND")
            self.refs[i].streaming = False
        with self._lock:
            self.behavior = None
            self._last_targets = []
