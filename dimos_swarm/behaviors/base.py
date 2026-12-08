"""What every swarm behaviour looks like.

A behaviour answers one question, twenty times a second: "where should each
drone be right now?" It returns one `Target` per drone, in the shared
north/east frame. It never talks to a drone itself. The fleet takes the
targets, limits how fast each drone is asked to move, and sends the setpoints.

That split is the reason only one process flies the drones: behaviours are
swapped in and out, but there is always exactly one writer per aircraft.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..fleet import Fleet


@dataclass
class Target:
    north: float              # metres north of the swarm origin
    east: float               # metres east of the swarm origin
    alt: float                # metres above the drone's own takeoff point
    yaw: float | None = None  # compass degrees, or None to leave the nose where it is
    # How fast this target is itself moving (m/s). A behaviour that knows its
    # target is travelling (a formation in transit, a point on an orbit) says so
    # here, and the fleet moves the drone along with it instead of chasing it.
    vel_north: float = 0.0
    vel_east: float = 0.0


class Behavior:
    name = "behavior"

    def start(self, fleet: Fleet) -> None:
        """Called once, when the fleet switches to this behaviour."""

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        """Called every control tick. `dt` is the time since the last call, in seconds."""
        raise NotImplementedError

    def finished(self) -> bool:
        """True once a behaviour with an end (a set number of orbit laps, going home) is done."""
        return False

    def at_rest(self) -> bool:
        """False while the behaviour itself still means to move the drones.

        A formation that has been told to go somewhere is not at rest until its
        centre gets there, even in the first instant when nothing has moved yet.
        Without this, "has the fleet arrived?" asked straight after a move
        command would wrongly answer yes.
        """
        return True

    def describe(self) -> str:
        return self.name


class Hold(Behavior):
    """Stay where you are. Each drone keeps its current spot at its own altitude layer."""

    name = "hold"

    def __init__(self, use_actual_position: bool = False) -> None:
        # After a safety stop we hold where the drones really are, not where
        # they were being told to go.
        self._use_actual = use_actual_position
        self._spots: list[tuple[float, float]] = []

    def start(self, fleet: Fleet) -> None:
        self._spots = []
        for i in range(fleet.count):
            if self._use_actual:
                north, east, _ = fleet.position(i)
            else:
                north, east = fleet.refs[i].north, fleet.refs[i].east
            self._spots.append((north, east))

    def targets(self, fleet: Fleet, dt: float) -> list[Target]:
        return [Target(n, e, fleet.altitudes[i]) for i, (n, e) in enumerate(self._spots)]
