"""The message the fleet module publishes on its `swarm_state` stream.

DimOS modules talk to each other over typed streams. This is the type for
ours: a snapshot of the whole swarm, published a few times a second. Any
module that declares `swarm_state: In[SwarmState]` receives it, which is how
the behaviour modules know where the drones are and whether they have arrived
without ever touching a drone themselves.

They are plain dataclasses so they can cross between DimOS's worker processes.
"""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class DroneSnapshot:
    number: int               # 1-based, as people say it: drone 1, drone 2, ...
    north: float              # metres north of the swarm origin
    east: float               # metres east of the swarm origin
    altitude: float           # metres above its own takeoff point
    heading: float            # compass degrees
    lat: float | None         # GPS latitude, degrees
    lon: float | None         # GPS longitude, degrees
    armed: bool
    mode: str                 # PX4 flight mode in words: OFFBOARD, HOLD, LAND, ...
    battery_pct: int          # -1 when not reported
    gps_fix: str              # "3D fix", "no fix", ...
    satellites: int           # -1 when not reported


@dataclass
class SwarmState:
    stamp: float                              # time.time() when the snapshot was taken
    connected: bool
    flying: bool                              # is the fleet streaming setpoints to anyone?
    settled: bool                             # is every drone sitting on its target?
    behavior: str                             # what the swarm is doing, in words
    altitudes: list[float] = field(default_factory=list)       # the altitude layer of each drone
    drones: list[DroneSnapshot] = field(default_factory=list)
    origin: tuple[float, float] | None = None                  # GPS of the shared frame's zero point
    center: tuple[float, float] | None = None                  # GPS of the middle of the group
    events: list[str] = field(default_factory=list)            # recent safety stops and the like
    text: str = ""                                             # the same state as the readable report skills return
    gps_text: str = ""                                         # the GPS report: coordinates and fix quality per drone
    max_range: float = 0.0                                     # metres from the origin the fleet will accept
    tallest: float | None = None                               # the tallest point in the area, as the user gave it (metres)

    @property
    def count(self) -> int:
        return len(self.drones)
