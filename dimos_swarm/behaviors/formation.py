"""Formation flying: the fleet holds a rigid shape around a moving centre point.

This is the "virtual structure" method. Nobody is the leader. There is an
imaginary centre point and each drone has a fixed slot relative to it, written
as (forward, right) in metres for a formation facing `heading`. To move the
formation you move the centre; to turn it you change the heading. Every slot
follows, so the shape stays rigid.

Shapes (all work for any number of drones):
  line     side by side, perpendicular to the heading
  column   nose to tail along the heading, drone 1 in front
  vee      drone 1 at the point, the rest fanned out behind left and right
  echelon  a diagonal: each drone behind and to the right of the one before
  ring     evenly spaced on a circle (three drones make a triangle)
  x        drone 1 in the centre, the rest along four diagonal arms.
           A full X needs five drones. With three you get the centre and the
           two front arms.

Upright: the same shapes standing in the air instead of lying flat. Each slot's "forward"
becomes height above the centre and its "right" stays sideways, so every drone sits in ONE
vertical plane facing the heading (none ahead of or behind another). Three drones in a
ring make an equilateral triangle with drone 1 on top.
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

MAX_TURN_DEG_S = 30.0   # how fast the shape swings round its centre
TURN_EDGE_SPEED = 2.0   # m/s: how fast the outermost drone's slot may travel while the shape turns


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


def upright_heights(shape: str, count: int, spacing: float) -> list[float]:
    """Metres above the lowest drone for each drone, when the shape stands upright (lowest is 0)."""
    ups = [forward for forward, _ in shape_slots(shape, count, spacing)]
    low = min(ups)
    return [u - low for u in ups]


class Formation(Behavior):
    name = "formation"

    def __init__(
        self,
        shape: str = "vee",
        spacing: float = 6.0,
        heading: float = 0.0,
        center: tuple[float, float] | None = None,
        speed: float = 2.5,
        upright: bool = False,
    ) -> None:
        self.shape = shape
        self.upright = upright          # slots stand in one vertical plane; heights come from the fleet's altitudes
        self.spacing = spacing
        self.heading = heading % 360.0
        self.speed = speed
        self.accel = 1.0                # m/s^2, how gently the whole formation starts and stops
        self._center_speed = 0.0
        self._given_center = center
        self.center = (0.0, 0.0)        # where the formation centre is now
        self.center_goal = (0.0, 0.0)   # where it has been asked to go
        self._slots: list[tuple[float, float]] = []
        self._heading_now = self.heading   # the angle the slots are drawn at; it swings toward `heading`
        self._radius = 0.0                 # furthest slot from the centre, metres

    def start(self, fleet: Fleet) -> None:
        self._slots = shape_slots(self.shape, fleet.count, self.spacing)
        self._heading_now = self.heading
        self._radius = max((abs(r) if self.upright else math.hypot(f, r)) for f, r in self._slots)
        if self._given_center is not None:
            self.center = self._given_center
        else:
            # Form up around wherever the fleet already is.
            self.center = (
                sum(ref.north for ref in fleet.refs) / fleet.count,
                sum(ref.east for ref in fleet.refs) / fleet.count,
            )
        self.center_goal = self.center

    # -- things the user can change while the formation is flying --

    def move_by(self, north: float, east: float) -> None:
        self.center_goal = (self.center_goal[0] + north, self.center_goal[1] + east)

    def move_to(self, north: float, east: float) -> None:
        self.center_goal = (north, east)

    def turn_to(self, heading: float) -> None:
        self.heading = heading % 360.0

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
        # Turn the shape as a rigid body: the slots swing round the centre along arcs. Jumping them to the
        # new angle would send each drone straight across the shape, through the others, for a big turn.
        gap = geo.wrap_180(self.heading - self._heading_now)
        if abs(gap) > 1e-9:
            rate = MAX_TURN_DEG_S if self._radius < 1e-6 else min(MAX_TURN_DEG_S, math.degrees(TURN_EDGE_SPEED / self._radius))
            self._heading_now = (self._heading_now + max(-rate * dt, min(rate * dt, gap))) % 360.0
        out = []
        for i, (forward, right) in enumerate(self._slots):
            # Upright: "forward" is height (the fleet's altitudes carry it), so nothing is ahead or behind.
            off_north, off_east = geo.rotate_to_north_east(0.0 if self.upright else forward, right, self._heading_now)
            out.append(
                Target(
                    self.center[0] + off_north,
                    self.center[1] + off_east,
                    fleet.altitudes[i],
                    self.heading,
                    vel_north,      # every slot moves with the centre
                    vel_east,
                )
            )
        return out

    def at_rest(self) -> bool:
        arrived = math.hypot(self.center_goal[0] - self.center[0], self.center_goal[1] - self.center[1]) < 0.05
        return arrived and abs(geo.wrap_180(self.heading - self._heading_now)) < 0.5

    def describe(self) -> str:
        return (
            f"formation '{self.shape}'{' standing upright' if self.upright else ''}, {self.spacing:g} m spacing, heading {self.heading:.0f}, "
            f"centre {self.center[0]:+.1f} m north {self.center[1]:+.1f} m east"
        )
