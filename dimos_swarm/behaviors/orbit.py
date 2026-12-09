"""Orbit: the fleet circles a point, such as a building, with every nose pointed at it.

The drones are spread evenly round the circle (three drones are 120 degrees
apart) and each keeps its own altitude layer, so the group looks at the
building from three sides and three heights at once.

It runs in two phases:
  joining   each drone flies to its starting point on the circle and waits
  orbiting  once all are in place, the whole circle starts to turn

Waiting for everyone before turning is what keeps the spacing even. A drone
that started further away would otherwise spend the first lap catching up.

Joining never cuts across the circle. The thing being circled is inside it, and
a straight line from where a drone is to a starting point a third of the way
round passes well inside. So each drone first flies straight to the NEAREST
point of the circle, which keeps it outside, and then slides round the circle
to its starting point. Drones sliding round at the same time pass over and
under each other on their altitude layers.
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

MIN_RADIUS_M = 5.0
_JOINED_WITHIN_M = 2.0
_ON_CIRCLE_WITHIN_M = 2.0   # a joining drone this close to the circle may start sliding round it


def _wrap_pi(angle: float) -> float:
    """Wrap an angle in radians to -pi..pi, for the shorter way round."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Orbit(Behavior):
    name = "orbit"

    def __init__(
        self,
        center: tuple[float, float],
        radius: float = 25.0,
        speed: float = 2.5,
        laps: float = 1.0,
        clockwise: bool = True,
    ) -> None:
        if radius < MIN_RADIUS_M:
            raise ValueError(f"Radius must be at least {MIN_RADIUS_M:g} m.")
        if laps < 0:
            raise ValueError("Laps cannot be negative. Use 0 to circle until told to stop.")
        self.center = center
        self.radius = radius
        self.speed = speed
        self.laps = laps                  # 0 means: keep circling until the user says otherwise
        self.clockwise = clockwise
        self.phase = "joining"
        self.turned = 0.0       # radians travelled round the circle so far
        self.accel = 1.0        # m/s^2 along the circle, for a gentle start and stop
        self._speed_now = 0.0
        self._start_bearing = 0.0  # radians, compass bearing from the centre to drone 1's start point
        self._join_bearing: dict[int, float] = {}   # while joining: where on the circle each drone is aimed, radians
        self._join_speed: dict[int, float] = {}     # ... and how fast that point is sliding round, m/s

    def start(self, fleet: Fleet) -> None:
        # Put drone 1's starting point on the side of the circle it is already
        # nearest to, so nobody has to fly across the middle to join.
        ref = fleet.refs[0]
        self._start_bearing = math.atan2(ref.east - self.center[1], ref.north - self.center[0])
        self.phase = "joining"
        self.turned = 0.0
        self._join_bearing = {}
        self._join_speed = {}

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        direction = 1.0 if self.clockwise else -1.0
        if self.phase == "joining":
            if not self._all_joined(fleet):
                return self._join_targets(fleet, direction, dt)
            self.phase = "orbiting"
        now_speed = 0.0
        if self.phase == "orbiting":
            total = self.laps * 2 * math.pi if self.laps > 0 else math.inf
            left_m = (total - self.turned) * self.radius          # metres of circle still to fly (infinite when endless)
            # Ease in from rest and ease out before the last lap ends.
            now_speed = min(self.speed, self._speed_now + self.accel * dt, math.sqrt(2.0 * self.accel * max(left_m, 0.0)))
            now_speed = max(now_speed, 0.2)                       # keep creeping so the lap always completes
            self.turned += (now_speed / self.radius) * dt         # angular speed = speed / radius
            if self.turned >= total:
                self.turned = total
                self.phase = "done"
                now_speed = 0.0
        self._speed_now = now_speed
        return self._points(fleet, self._start_bearing + direction * self.turned, direction, now_speed)

    def _points(self, fleet: Fleet, base_bearing: float, direction: float, speed: float = 0.0) -> list[Target]:
        out = []
        for i in range(fleet.count):
            bearing = base_bearing + direction * 2 * math.pi * i / fleet.count
            north = self.center[0] + self.radius * math.cos(bearing)
            east = self.center[1] + self.radius * math.sin(bearing)
            look_at_center = geo.bearing_deg(north, east, self.center[0], self.center[1])
            # Velocity along the circle: at right angles to the line from the centre.
            vel_north = -math.sin(bearing) * speed * direction
            vel_east = math.cos(bearing) * speed * direction
            out.append(Target(north, east, fleet.altitudes[i], look_at_center, vel_north, vel_east))
        return out

    def start_points(self, fleet: Fleet) -> list[Target]:
        """Where each drone waits on the circle before it starts to turn."""
        return self._points(fleet, self._start_bearing, 1.0 if self.clockwise else -1.0)

    def _join_targets(self, fleet: Fleet, direction: float, dt: float) -> list[Target]:
        """Targets while joining: out to the nearest point of the circle, then round it to the start point."""
        out = []
        for i in range(fleet.count):
            slot = self._start_bearing + direction * 2 * math.pi * i / fleet.count
            if i not in self._join_bearing:
                # Aim first at the point of the circle on the drone's own side of the centre.
                ref = fleet.refs[i]
                d_north, d_east = ref.north - self.center[0], ref.east - self.center[1]
                self._join_bearing[i] = math.atan2(d_east, d_north) if math.hypot(d_north, d_east) > 0.5 else slot
                self._join_speed[i] = 0.0
            bearing = self._join_bearing[i]
            left = _wrap_pi(slot - bearing)             # how far round the start point still is, signed
            north, east, _ = fleet.position(i)
            on_circle = abs(geo.distance(north, east, *self.center) - self.radius) <= _ON_CIRCLE_WITHIN_M
            speed, way = 0.0, math.copysign(1.0, left)
            if on_circle and dt > 0 and abs(left) > 1e-9:
                # Slide round, easing in and easing out before the start point.
                speed = min(
                    self.speed, math.sqrt(2.0 * self.accel * abs(left) * self.radius), self._join_speed[i] + self.accel * dt
                )
                step = min(abs(left), speed / self.radius * dt)
                bearing += way * step
                speed = step * self.radius / dt
            self._join_bearing[i], self._join_speed[i] = bearing, speed
            point_north = self.center[0] + self.radius * math.cos(bearing)
            point_east = self.center[1] + self.radius * math.sin(bearing)
            out.append(
                Target(
                    point_north,
                    point_east,
                    fleet.altitudes[i],
                    geo.bearing_deg(point_north, point_east, self.center[0], self.center[1]),
                    -math.sin(bearing) * speed * way,
                    math.cos(bearing) * speed * way,
                )
            )
        return out

    def _all_joined(self, fleet: Fleet) -> bool:
        """Is every drone the fleet is flying at its start point? (One that dropped out is not waited for.)"""
        start_points = self.start_points(fleet)
        for i in fleet.active():
            north, east, _ = fleet.position(i)
            if geo.distance(north, east, start_points[i].north, start_points[i].east) > _JOINED_WITHIN_M:
                return False
        return True

    def finished(self) -> bool:
        return self.phase == "done"

    def at_rest(self) -> bool:
        return self.phase == "done"

    def laps_done(self) -> float:
        return self.turned / (2 * math.pi)

    def describe(self) -> str:
        way = "clockwise" if self.clockwise else "counter-clockwise"
        return (
            f"orbit {way} round {self.center[0]:+.1f} m north {self.center[1]:+.1f} m east, "
            f"radius {self.radius:g} m, {self.phase}, "
            + (f"{self.laps_done():.2f} laps so far, until told to stop" if self.laps <= 0 else f"{self.laps_done():.2f} of {self.laps:g} laps")
        )
