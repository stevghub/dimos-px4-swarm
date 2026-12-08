"""The Spec the behaviour modules use to reach the fleet module.

In DimOS, one module calls another through a *Spec*: a Protocol listing the
methods it needs. A module declares `_fleet: SwarmFleetSpec`, and when the
blueprint is built DimOS finds the module that provides these methods as RPCs
(here, `SwarmFleetModule`) and injects a proxy for it. Calling a method on the
proxy is a remote procedure call into the fleet module's process.

Every method returns a short sentence. A refusal starts with "Refused:" or
"Not ready:" so callers can tell the two apart with `refused()`.
"""
from __future__ import annotations

from typing import Protocol

from dimos.spec.utils import Spec

from .messages import SwarmState


class SwarmFleetSpec(Spec, Protocol):
    def fleet_state(self) -> SwarmState: ...

    def fleet_formation(
        self, shape: str, spacing: float, heading: float, heights: str = "", altitude: float = 0.0
    ) -> str: ...

    def fleet_turn(self, heading: float) -> str: ...

    def fleet_move_by(self, north: float, east: float) -> str: ...

    def fleet_go_to(self, north: float, east: float, speed: float) -> str: ...

    def fleet_follow(self, leader: int, gap: float, layout: str) -> str: ...

    def fleet_follow_layout(self, layout: str, gap: float) -> str: ...

    def fleet_follow_slot(self, drone: int, behind: float, right: float) -> str: ...

    def fleet_set_altitudes(self, altitudes: list[float]) -> str: ...

    def fleet_orbit(
        self,
        north: float,
        east: float,
        radius: float,
        laps: float,
        speed: float,
        clockwise: bool,
        climb_first: list[float] | None = None,
    ) -> str: ...


def refused(answer: str) -> bool:
    """Did the fleet module turn the request down?"""
    return answer.startswith(("Refused:", "Not ready:"))
