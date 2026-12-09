"""Formation flying: the fleet holds a rigid shape around a moving centre point.

This is the "virtual structure" method. Nobody is the leader. There is an
imaginary centre point and each drone has a fixed slot relative to it, written
as (forward, right) in metres for a formation facing `heading`. To move the
formation you move the centre; to turn it you change the heading. Every slot
follows, so the shape stays rigid.

Turning is rigid too. A new heading is not jumped to: the heading swings round
to it at a steady rate, so every drone sweeps an arc about the centre and the
distances between the drones never change. (Jumping would send each drone in a
straight line to its new slot, and on a half turn those lines all cross in the
middle. At one height that is a collision course.)

Shapes (all work for any number of drones):
  line     side by side, perpendicular to the heading
  column   nose to tail along the heading, drone 1 in front
  vee      drone 1 at the point, the rest fanned out behind left and right
  echelon  a diagonal: each drone behind and to the right of the one before
  ring     evenly spaced on a circle (three drones make a triangle)
  x        drone 1 in the centre, the rest along four diagonal arms.
           A full X needs five drones. With three you get the centre and the
           two front arms.
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

SHAPES = ("line", "column", "vee", "echelon", "ring", "x")

_DIAGONAL = math.sqrt(0.5)  # 45 degrees: equal parts forward and sideways
MAX_TURN_RATE_DPS = 30.0    # the fastest a formation swings round, however small it is


def shape_slots(shape: str, count: int, spacing: float) -> list[tuple[float, float]]:
    """(forward, right) offset in metres for each drone, for a formation facing forward."""
    if shape not in SHAPES:
        raise ValueError(f"Unknown shape '{shape}'. Choose from: {', '.join(SHAPES)}.")
    slots: list[tuple[float, float]] = []
    if shape == "line":
        slots = [(0.0, (i - (count - 1) / 2) * spacing) for i in range(count)]
    elif shape == "column":
        slots = [(((count - 1) / 2 - i) * spacing, 0.0) for i in range(count)]
    elif shape == "vee":
        for i in range(count):
            rank = (i + 1) // 2                 # 0 for the point, then 1, 1, 2, 2, ...
            side = -1 if i % 2 == 1 else 1      # odd drones go left, even go right
            slots.append((-rank * spacing * _DIAGONAL, side * rank * spacing * _DIAGONAL))
    elif shape == "echelon":
        slots = [(-i * spacing * _DIAGONAL, i * spacing * _DIAGONAL) for i in range(count)]
    elif shape == "ring":
        # `spacing` is the distance between neighbours; work out the radius that gives it.
        radius = spacing / (2 * math.sin(math.pi / count)) if count > 1 else 0.0
        for i in range(count):
            angle = 2 * math.pi * i / count     # drone 1 at the front, then clockwise
            slots.append((radius * math.cos(angle), radius * math.sin(angle)))
    elif shape == "x":
        arms = [(1, -1), (1, 1), (-1, 1), (-1, -1)]  # front-left, front-right, back-right, back-left
        slots.append((0.0, 0.0))
        for i in range(1, count):
            fwd, right = arms[(i - 1) % 4]
            rank = (i - 1) // 4 + 1
            slots.append((fwd * rank * spacing * _DIAGONAL, right * rank * spacing * _DIAGONAL))
        return slots  # the centre drone IS the centre; do not re-centre
    # Centre the shape on its middle so "the formation's position" means its centroid.
    mean_fwd = sum(s[0] for s in slots) / count
    mean_right = sum(s[1] for s in slots) / count
    return [(f - mean_fwd, r - mean_right) for f, r in slots]


class Formation(Behavior):
    name = "formation"

    def __init__(
        self,
        shape: str = "vee",
        spacing: float = 6.0,
        heading: float = 0.0,
        center: tuple[float, float] | None = None,
        speed: float = 2.5,
    ) -> None:
        self.shape = shape
        self.spacing = spacing
        self.heading = heading % 360.0          # the way the formation faces now
        self.heading_goal = self.heading        # the way it has been asked to face
        self.speed = speed
        self.accel = 1.0                # m/s^2, how gently the whole formation starts and stops
        self._center_speed = 0.0
        self._turn_rate = 0.0           # deg/s, how fast the heading is swinging right now
        self._reach = 0.0               # m, the furthest slot from the centre
        self._given_center = center
        self.center = (0.0, 0.0)        # where the formation centre is now
        self.center_goal = (0.0, 0.0)   # where it has been asked to go
        self._slots: list[tuple[float, float]] = []

    def start(self, fleet: Fleet) -> None:
        self._slots = shape_slots(self.shape, fleet.count, self.spacing)
        self._reach = max((math.hypot(f, r) for f, r in self._slots), default=0.0)
        if self._given_center is not None:
            self.center = self._given_center
        else:
            # Form up around wherever the drones being flown already are.
            flown = fleet.active()
            self.center = (
                sum(fleet.refs[i].north for i in flown) / len(flown),
                sum(fleet.refs[i].east for i in flown) / len(flown),
            )
        self.center_goal = self.center

    # -- things the user can change while the formation is flying --

    def move_by(self, north: float, east: float) -> None:
        self.center_goal = (self.center_goal[0] + north, self.center_goal[1] + east)

    def move_to(self, north: float, east: float) -> None:
        self.center_goal = (north, east)

    def turn_to(self, heading: float) -> None:
        """Ask the formation to face `heading`. It swings round the shorter way, as a rigid shape."""
        self.heading_goal = heading % 360.0

    def _swing(self, dt: float) -> float:
        """Move the heading toward its goal. Returns the turn rate in rad/s, clockwise positive."""
        left = geo.wrap_180(self.heading_goal - self.heading)
        if dt <= 0.0 or abs(left) < 1e-9:
            self._turn_rate = 0.0
            return 0.0
        # The outermost drone sets the pace: it may use what is left of the formation's speed
        # after the centre's own travel, and it speeds up and slows down as gently as the centre does.
        reach = max(self._reach, 0.5)
        tip_speed = max(self.speed - self._center_speed, 0.5)
        rate_limit = min(MAX_TURN_RATE_DPS, math.degrees(tip_speed / reach))
        rate_accel = math.degrees(self.accel / reach)
        rate = min(rate_limit, math.sqrt(2.0 * rate_accel * abs(left)), self._turn_rate + rate_accel * dt)
        step = math.copysign(min(abs(left), rate * dt), left)
        self.heading = (self.heading + step) % 360.0
        self._turn_rate = abs(step) / dt
        return math.radians(step / dt)

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        # Walk the centre toward its goal at the formation speed. Every slot is
        # computed from the same centre, so all drones translate together.
        d_north, d_east = self.center_goal[0] - self.center[0], self.center_goal[1] - self.center[1]
        dist = math.hypot(d_north, d_east)
        # Speed up and slow down gently: never faster than can be stopped by the goal.
        wanted = min(self.speed, math.sqrt(2.0 * self.accel * dist), self._center_speed + self.accel * dt)
        step = min(dist, wanted * dt)
        vel_north = vel_east = 0.0
        if dist > 1e-6 and dt > 0:
            self.center = (self.center[0] + d_north / dist * step, self.center[1] + d_east / dist * step)
            vel_north, vel_east = d_north / dist * step / dt, d_east / dist * step / dt
        self._center_speed = step / dt if dt > 0 else 0.0
        turn = self._swing(dt)
        out = []
        for i, (forward, right) in enumerate(self._slots):
            off_north, off_east = geo.rotate_to_north_east(forward, right, self.heading)
            out.append(
                Target(
                    self.center[0] + off_north,
                    self.center[1] + off_east,
                    fleet.altitudes[i],
                    self.heading,
                    # Every slot moves with the centre, and while the formation swings round it
                    # also moves at right angles to its own offset from the centre.
                    vel_north - turn * off_east,
                    vel_east + turn * off_north,
                )
            )
        return out

    def at_rest(self) -> bool:
        arrived = math.hypot(self.center_goal[0] - self.center[0], self.center_goal[1] - self.center[1]) < 0.05
        return arrived and abs(geo.wrap_180(self.heading_goal - self.heading)) < 0.05

    def describe(self) -> str:
        return (
            f"formation '{self.shape}', {self.spacing:g} m spacing, heading {self.heading:.0f}"
            + (f" (turning to {self.heading_goal:.0f})" if abs(geo.wrap_180(self.heading_goal - self.heading)) >= 0.05 else "")
            + ", "
            f"centre {self.center[0]:+.1f} m north {self.center[1]:+.1f} m east"
        )
