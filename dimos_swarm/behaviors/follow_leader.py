"""Follow the leader: one drone goes where it is told, the others trail behind it.

Unlike a formation, there IS a special drone here. The followers do not hold
slots around an imaginary point; they watch where the leader actually is
(from its telemetry) and line up behind it along the direction it is
travelling. Follower 1 sits `gap` metres behind the leader, follower 2 sits
`gap` metres behind follower 1's slot, and so on.

The trade-off against a formation: it reacts to what the leader really does,
including being blown off course, but every error the leader makes is passed
down the line, and if the leader stops reporting the followers have nothing
to follow. (The fleet's safety stop covers that last case.)
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

_MIN_SPEED_FOR_COURSE = 0.5   # m/s; slower than this, the direction of travel is just noise
_COURSE_SMOOTHING_S = 1.0     # how quickly the followers swing round when the leader turns
_VELOCITY_SMOOTHING_S = 0.5   # how much the leader's measured velocity is smoothed


class FollowLeader(Behavior):
    name = "follow the leader"

    def __init__(self, leader: int = 0, gap: float = 6.0, speed: float = 2.0) -> None:
        self.leader = leader          # 0-based index of the leading drone
        self.gap = gap
        self.speed = speed            # how fast the leader is asked to travel
        self.goal = (0.0, 0.0)        # where the leader has been asked to go
        self._leader_point = (0.0, 0.0)  # the point the leader is being walked toward the goal on
        self.accel = 1.0              # m/s^2, how gently the leader starts and stops
        self._point_speed = 0.0
        self._leader_vel = (0.0, 0.0)  # the leader's measured velocity, smoothed
        self.course = 0.0             # compass direction the line trails away from

    def start(self, fleet: Fleet) -> None:
        if not 0 <= self.leader < fleet.count:
            raise ValueError(f"Leader must be between 1 and {fleet.count}.")
        ref = fleet.refs[self.leader]
        self._leader_point = (ref.north, ref.east)
        self.goal = self._leader_point
        self.course = fleet.links[self.leader].state.heading

    # -- things the user can change while following --

    def lead_by(self, north: float, east: float) -> None:
        self.goal = (self.goal[0] + north, self.goal[1] + east)

    def lead_to(self, north: float, east: float) -> None:
        self.goal = (north, east)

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

        # 2. Which way is the leader really travelling? Use its measured velocity,
        #    smoothed, and keep the last direction when it is hovering.
        raw_north, raw_east = fleet.velocity(self.leader)
        # Measured velocity is jittery. Smooth it before handing it to the followers,
        # or they would be told to twitch along with every bit of noise.
        blend_vel = min(1.0, dt / _VELOCITY_SMOOTHING_S) if dt > 0 else 0.0
        self._leader_vel = (
            self._leader_vel[0] + (raw_north - self._leader_vel[0]) * blend_vel,
            self._leader_vel[1] + (raw_east - self._leader_vel[1]) * blend_vel,
        )
        vel_north, vel_east = self._leader_vel
        if math.hypot(vel_north, vel_east) > _MIN_SPEED_FOR_COURSE and dt > 0:
            measured = math.degrees(math.atan2(vel_east, vel_north)) % 360.0
            blend = min(1.0, dt / _COURSE_SMOOTHING_S)
            self.course = (self.course + geo.wrap_180(measured - self.course) * blend) % 360.0

        # 3. Followers line up behind the leader's ACTUAL position.
        lead_north, lead_east, _ = fleet.position(self.leader)
        out: list[Target] = [Target(0.0, 0.0, 0.0)] * fleet.count
        out[self.leader] = Target(
            self._leader_point[0], self._leader_point[1], fleet.altitudes[self.leader], self.course, *point_vel
        )
        place = 0
        for i in range(fleet.count):
            if i == self.leader:
                continue
            place += 1
            back_north, back_east = geo.rotate_to_north_east(-self.gap * place, 0.0, self.course)
            # The follower's slot moves as fast as the leader does, so ride along with it.
            out[i] = Target(
                lead_north + back_north, lead_east + back_east, fleet.altitudes[i], self.course, vel_north, vel_east
            )
        return out

    def at_rest(self) -> bool:
        return math.hypot(self.goal[0] - self._leader_point[0], self.goal[1] - self._leader_point[1]) < 0.05

    def describe(self) -> str:
        return (
            f"following drone {self.leader + 1}, {self.gap:g} m gaps, course {self.course:.0f}, "
            f"leader goal {self.goal[0]:+.1f} m north {self.goal[1]:+.1f} m east"
        )
