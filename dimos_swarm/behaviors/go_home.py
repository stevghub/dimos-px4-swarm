"""Go home: every drone flies back above its own takeoff point.

Each drone keeps its altitude layer on the way, so paths that cross on the way
back are still separated by height. The fleet lands once all have arrived.
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

_ARRIVED_WITHIN_M = 0.8
_ARRIVED_BELOW_SPEED = 0.4   # m/s
_ARRIVED_FOR_S = 1.0         # how long both must stay true


class GoHome(Behavior):
    name = "going home"

    def __init__(self) -> None:
        self._done = False
        self._good_for = 0.0

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        out = [Target(north, east, fleet.altitudes[i]) for i, (north, east) in enumerate(fleet.home)]
        # "Arrived" means over the takeoff point AND stopped, for a full second.
        # Being close is not enough: a drone coming in fast passes over its home
        # point on the way to overshooting it. (Flight testing caught exactly that:
        # the old check said "home" while the drones were still doing 3 m/s.)
        # Only the drones the fleet is flying count: one that dropped out is not coming.
        here = all(
            geo.distance(*fleet.position(i)[:2], out[i].north, out[i].east) <= _ARRIVED_WITHIN_M
            and math.hypot(*fleet.velocity(i)) <= _ARRIVED_BELOW_SPEED
            for i in fleet.active()
        )
        self._good_for = self._good_for + dt if here else 0.0
        if self._good_for >= _ARRIVED_FOR_S:
            self._done = True   # stays true: a later wobble does not un-arrive the fleet
        return out

    def finished(self) -> bool:
        return self._done
