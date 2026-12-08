"""Go home: every drone flies back above its own takeoff point.

Each drone keeps its altitude layer on the way, so paths that cross on the way
back are still separated by height. The fleet lands once all have arrived.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

from .. import geo
from .base import Behavior, Target

if TYPE_CHECKING:
    from ..fleet import Fleet

_ARRIVED_WITHIN_M = 0.8


class GoHome(Behavior):
    name = "going home"

    def __init__(self) -> None:
        self._done = False

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        out = [Target(north, east, fleet.altitudes[i]) for i, (north, east) in enumerate(fleet.home)]
        self._done = all(
            geo.distance(*fleet.position(i)[:2], t.north, t.east) <= _ARRIVED_WITHIN_M for i, t in enumerate(out)
        )
        return out

    def finished(self) -> bool:
        return self._done
