"""Follow the leader: one drone goes where it is told, the others fly the path it flew.

Unlike a formation, there IS a special drone here. The leader is walked toward
its goal. While it flies, its real position (from telemetry) is recorded as a
trail of breadcrumbs. Each follower is then sent to the point on that trail a
set distance of path behind the leader, so it passes through the same corners
the leader did instead of cutting across them.

Where each follower sits is a (behind, right) slot, in metres:

    behind  how far back along the leader's path (0 = level with the leader)
    right   how far to the right of the path (negative = left)

Slots come from a named layout, and any single drone can be moved afterwards:

    column    nose to tail on the path, drone after drone
    vee       followers alternate left and right behind the leader (odd ones left)
    echelon   a diagonal trailing off to the right
    line      abreast: followers alternate left and right, level with the leader
    custom    what you get after moving one drone by hand

Two limits worth knowing. A sideways offset is measured square to the path, so
on a bend tighter than the offset the inside drone's path folds over itself;
keep offsets well below the turn radius. And the trail is the leader's real
flight, so every wobble and overshoot it makes is flown by the followers too.
If the leader stops reporting, the followers have nothing to follow (the
fleet's safety stop covers that).
"""
from __future__ import annotations

import math
from bisect import bisect_right
from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

LAYOUTS = ("column", "vee", "echelon", "line")

MIN_SLOT_SEPARATION_M = 3.0   # two slots, or a slot and the leader, may never be closer than this
_DIAGONAL = math.sqrt(0.5)    # 45 degrees: equal parts back and sideways

_MIN_SPEED_FOR_COURSE = 0.5   # m/s; slower than this, the direction of travel is just noise
_COURSE_SMOOTHING_S = 1.0     # how quickly the leader's nose swings round when it turns
_VELOCITY_SMOOTHING_S = 0.5   # how much the leader's measured velocity is smoothed
_TRAIL_STEP_M = 1.0           # a breadcrumb is dropped each time the leader moves this far
_KEEP_TRAIL_M = 250.0         # how much of the leader's path is remembered
_TANGENT_WINDOW_M = 1.5       # the path direction is measured over this much path either side


def layout_slots(layout: str, followers: int, gap: float) -> list[tuple[float, float]]:
    """(behind, right) for follower 1, 2, ... of a named layout. `gap` is the distance between neighbours."""
    if layout not in LAYOUTS:
        raise ValueError(f"Unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}.")
    slots: list[tuple[float, float]] = []
    for k in range(1, followers + 1):
        rank = (k + 1) // 2                      # 1, 1, 2, 2, ...
        side = -1.0 if k % 2 == 1 else 1.0       # odd followers go left, even go right
        if layout == "column":
            slots.append((k * gap, 0.0))
        elif layout == "vee":
            slots.append((rank * gap * _DIAGONAL, side * rank * gap * _DIAGONAL))
        elif layout == "echelon":
            slots.append((k * gap * _DIAGONAL, k * gap * _DIAGONAL))
        else:  # line
            slots.append((0.0, side * rank * gap))
    return slots


class FollowLeader(Behavior):
    name = "follow the leader"

    def __init__(self, leader: int = 0, gap: float = 6.0, speed: float = 2.0, layout: str = "column") -> None:
        if layout not in LAYOUTS:
            raise ValueError(f"Unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}.")
        self.leader = leader          # 0-based index of the leading drone
        self.gap = gap
        self.layout = layout          # a name from LAYOUTS, or "custom"
        self.speed = speed            # how fast the leader is asked to travel
        self.goal = (0.0, 0.0)        # where the leader has been asked to go
        self._leader_point = (0.0, 0.0)  # the point the leader is being walked toward the goal on
        self.accel = 1.0              # m/s^2, how gently the leader starts and stops
        self._point_speed = 0.0
        self._leader_vel = (0.0, 0.0)  # the leader's measured velocity, smoothed
        self.course = 0.0             # compass direction the leader's nose points
        self._count = 0
        self._slots: dict[int, tuple[float, float]] = {}   # drone index -> (behind, right)
        self._trail: list[tuple[float, float]] = []        # where the leader has really been
        self._along: list[float] = []                      # path length from the oldest crumb to each crumb
        self._head = (0.0, 0.0)                            # where the leader is now
        self._start_course = 0.0

    def start(self, fleet: Fleet) -> None:
        if not 0 <= self.leader < fleet.count:
            raise ValueError(f"Leader must be between 1 and {fleet.count}.")
        self._count = fleet.count
        ref = fleet.refs[self.leader]
        self._leader_point = (ref.north, ref.east)
        self.goal = self._leader_point
        self.course = self._start_course = fleet.links[self.leader].state.heading
        self._trail = [(ref.north, ref.east)]
        self._along = [0.0]
        self._head = (ref.north, ref.east)
        self._arrange(self.layout, self.gap)

    # -- things the user can change while following --

    def lead_by(self, north: float, east: float) -> None:
        self.goal = (self.goal[0] + north, self.goal[1] + east)

    def lead_to(self, north: float, east: float) -> None:
        self.goal = (north, east)

    def followers(self) -> list[int]:
        """0-based indices of the drones that follow, in drone order."""
        return [i for i in range(self._count) if i != self.leader]

    def slot(self, drone: int) -> tuple[float, float]:
        """(behind, right) of a follower."""
        return self._slots[drone]

    def set_layout(self, layout: str, gap: float | None = None) -> None:
        """Move every follower to a named layout (and, optionally, a new gap between neighbours)."""
        self._arrange(layout, self.gap if gap is None else gap)

    def set_slot(self, drone: int, behind: float, right: float) -> None:
        """Put one follower at (behind, right) metres from the leader's path. The layout becomes 'custom'."""
        if drone == self.leader or drone not in self._slots:
            raise ValueError(f"Drone {drone + 1} is not a follower.")
        proposed = dict(self._slots)
        proposed[drone] = (behind, right)
        self._check_apart(proposed)
        self._slots = proposed
        self.layout = "custom"

    def _arrange(self, layout: str, gap: float) -> None:
        slots = layout_slots(layout, self._count - 1, gap)
        proposed = dict(zip(self.followers(), slots))
        self._check_apart(proposed)
        self._slots = proposed
        self.layout = layout
        self.gap = gap

    @staticmethod
    def _check_apart(slots: dict[int, tuple[float, float]]) -> None:
        spots = {"the leader": (0.0, 0.0)}
        spots.update({f"drone {i + 1}": s for i, s in slots.items()})
        names = list(spots)
        for a in range(len(names)):
            for b in range(a + 1, len(names)):
                (b1, r1), (b2, r2) = spots[names[a]], spots[names[b]]
                if math.hypot(b1 - b2, r1 - r2) < MIN_SLOT_SEPARATION_M - 1e-9:
                    raise ValueError(
                        f"{names[a]} and {names[b]} would be closer than {MIN_SLOT_SEPARATION_M:g} m."
                    )

    # -- the leader's trail --

    def _record(self, north: float, east: float) -> None:
        """Remember where the leader really is, dropping a breadcrumb every metre or so."""
        self._head = (north, east)
        last = self._trail[-1]
        step = math.hypot(north - last[0], east - last[1])
        if step >= _TRAIL_STEP_M:
            self._trail.append((north, east))
            self._along.append(self._along[-1] + step)
            while len(self._trail) > 2 and self._along[-1] - self._along[1] > _KEEP_TRAIL_M:
                self._trail.pop(0)
                self._along.pop(0)
                base = self._along[0]
                self._along = [a - base for a in self._along]

    def path_point(self, behind: float) -> tuple[float, float]:
        """The point on the leader's path `behind` metres of path back from where it is now."""
        head = self._head
        if behind <= 0.0:
            return head
        last = self._trail[-1]
        to_last = math.hypot(head[0] - last[0], head[1] - last[1])
        if behind <= to_last:
            f = behind / to_last
            return head[0] + (last[0] - head[0]) * f, head[1] + (last[1] - head[1]) * f
        arc = self._along[-1] - (behind - to_last)     # path length from the oldest crumb
        if arc <= 0.0:
            # Further back than the leader has flown: carry on straight back along the way it set off.
            if len(self._trail) >= 2:
                d_n = self._trail[1][0] - self._trail[0][0]
                d_e = self._trail[1][1] - self._trail[0][1]
                course = math.degrees(math.atan2(d_e, d_n))
            else:
                course = self._start_course
            off_n, off_e = geo.rotate_to_north_east(arc, 0.0, course)    # arc is zero or negative
            return self._trail[0][0] + off_n, self._trail[0][1] + off_e
        j = min(bisect_right(self._along, arc) - 1, len(self._trail) - 2)
        seg = self._along[j + 1] - self._along[j]
        f = (arc - self._along[j]) / seg if seg > 1e-9 else 0.0
        a, b = self._trail[j], self._trail[j + 1]
        return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f

    def path_heading(self, behind: float) -> float:
        """Compass direction of travel along the leader's path, `behind` metres back."""
        older = self.path_point(behind + _TANGENT_WINDOW_M)
        newer = self.path_point(max(behind - _TANGENT_WINDOW_M, 0.0))
        d_n, d_e = newer[0] - older[0], newer[1] - older[1]
        if math.hypot(d_n, d_e) < 1e-6:
            return self.course
        return math.degrees(math.atan2(d_e, d_n)) % 360.0

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        # 1. The leader walks toward its goal at the leader speed.
        d_north, d_east = self.goal[0] - self._leader_point[0], self.goal[1] - self._leader_point[1]
        dist = math.hypot(d_north, d_east)
        wanted = min(self.speed, math.sqrt(2.0 * self.accel * dist), self._point_speed + self.accel * dt)
        step = min(dist, wanted * dt)
        point_vel = (0.0, 0.0)
        if dist > 1e-6 and dt > 0:
            self._leader_point = (
                self._leader_point[0] + d_north / dist * step,
                self._leader_point[1] + d_east / dist * step,
            )
            point_vel = (d_north / dist * step / dt, d_east / dist * step / dt)
        self._point_speed = step / dt if dt > 0 else 0.0

        # 2. Which way is the leader really travelling, and how fast? Use its measured velocity,
        #    smoothed, and keep the last direction when it is hovering.
        raw_north, raw_east = fleet.velocity(self.leader)
        blend_vel = min(1.0, dt / _VELOCITY_SMOOTHING_S) if dt > 0 else 0.0
        self._leader_vel = (
            self._leader_vel[0] + (raw_north - self._leader_vel[0]) * blend_vel,
            self._leader_vel[1] + (raw_east - self._leader_vel[1]) * blend_vel,
        )
        vel_north, vel_east = self._leader_vel
        leader_speed = math.hypot(vel_north, vel_east)
        if leader_speed > _MIN_SPEED_FOR_COURSE and dt > 0:
            measured = math.degrees(math.atan2(vel_east, vel_north)) % 360.0
            blend = min(1.0, dt / _COURSE_SMOOTHING_S)
            self.course = (self.course + geo.wrap_180(measured - self.course) * blend) % 360.0
        else:
            leader_speed = 0.0

        # 3. Remember where the leader really is, then put each follower on that path.
        lead_north, lead_east, _ = fleet.position(self.leader)
        self._record(lead_north, lead_east)
        out: list[Target] = [Target(0.0, 0.0, 0.0)] * fleet.count
        out[self.leader] = Target(
            self._leader_point[0], self._leader_point[1], fleet.altitudes[self.leader], self.course, *point_vel
        )
        for i in self.followers():
            behind, right = self._slots[i]
            heading = self.path_heading(behind)
            on_path = self.path_point(behind)
            off_north, off_east = geo.rotate_to_north_east(0.0, right, heading)
            h = math.radians(heading)
            # A follower's slot slides along the path as fast as the leader flies it.
            out[i] = Target(
                on_path[0] + off_north,
                on_path[1] + off_east,
                fleet.altitudes[i],
                heading,
                leader_speed * math.cos(h),
                leader_speed * math.sin(h),
            )
        return out

    def at_rest(self) -> bool:
        return math.hypot(self.goal[0] - self._leader_point[0], self.goal[1] - self._leader_point[1]) < 0.05

    def describe(self) -> str:
        slots = ", ".join(
            f"drone {i + 1} {self._slots[i][0]:g} m behind {self._slots[i][1]:+g} m right" for i in self.followers()
        )
        return (
            f"following drone {self.leader + 1} along its path, layout {self.layout} ({slots}), "
            f"leader goal {self.goal[0]:+.1f} m north {self.goal[1]:+.1f} m east"
        )
