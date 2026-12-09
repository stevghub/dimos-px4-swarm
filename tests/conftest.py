"""Test helpers: a stand-in fleet so behaviours can be tested as pure maths, with no drones."""
from __future__ import annotations

import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


class FakeFleet:
    """Has the few things a behaviour reads from a fleet, and nothing else."""

    def __init__(self, positions: list[tuple[float, float]], altitudes: list[float] | None = None) -> None:
        self.count = len(positions)
        self.altitudes = altitudes or [10.0 + 3.0 * i for i in range(self.count)]
        self.positions = [list(p) for p in positions]
        self.velocities = [[0.0, 0.0] for _ in positions]
        self.refs = [SimpleNamespace(north=p[0], east=p[1], alt=self.altitudes[i]) for i, p in enumerate(positions)]
        self.links = [SimpleNamespace(state=SimpleNamespace(heading=0.0)) for _ in positions]
        self.home = [tuple(p) for p in positions]

    def active(self) -> list[int]:
        return list(range(self.count))

    def position(self, i: int) -> tuple[float, float, float]:
        return self.positions[i][0], self.positions[i][1], self.altitudes[i]

    def velocity(self, i: int) -> tuple[float, float]:
        return self.velocities[i][0], self.velocities[i][1]


@pytest.fixture
def three_on_a_line() -> FakeFleet:
    """Three drones 3 m apart, west to east, like the simulator starts them."""
    return FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
