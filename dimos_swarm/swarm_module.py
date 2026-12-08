"""The DimOS module: one module that flies the whole fleet and offers it to the agent as skills.

Everything here is a thin layer. The flying is done by `Fleet` and the
behaviours, which have no DimOS in them and are tested on their own
(`scripts/swarm_demo.py`). Each `@skill` below checks its arguments, switches
the fleet to a behaviour, waits a moment for the drones to get there, and
reports the real state back to the agent as text.

Why one module instead of one per drone or one per behaviour: only one process
may send setpoints to a drone. Four modules each streaming their own idea of
where drone 2 should be would fight. So the fleet is the single writer, and
behaviours are swapped inside it.
"""
from __future__ import annotations

import threading
import time
from typing import Any

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.utils.logging_config import setup_logger

from . import altitude_layers, geo
from .behaviors import SHAPES, FollowLeader, Formation, GoHome, Hold, Orbit
from .behaviors.orbit import MIN_RADIUS_M
from .fleet import Fleet, default_connections

logger = setup_logger()

_MIN_SPACING_M = 3.0
_MAX_SPACING_M = 50.0
_SETTLE_WAIT_S = 25.0   # how long a skill waits for the drones before reporting back


class SwarmConfig(ModuleConfig):
    count: int = 3                    # number of drones
    base_port: int = 14540            # drone N listens on base_port + (N - 1)
    connections: list[str] = []       # explicit MAVLink links; overrides count/base_port
    max_speed: float = 4.0            # m/s, hard limit on how fast any drone is asked to move
    max_range: float = 300.0          # m, nothing is sent further than this from the origin


class SwarmModule(Module):
    """Flies several PX4 drones as one group."""

    dedicated_worker = True

    config: SwarmConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.fleet: Fleet | None = None
        self._connect_message = "Not connected yet."
        self._connect_thread: threading.Thread | None = None
        self._home_thread: threading.Thread | None = None

    # ---- lifecycle -----------------------------------------------------------

    @rpc
    def start(self) -> None:
        super().start()
        # Connect in the background so DimOS does not wait on the simulator.
        self._connect_thread = threading.Thread(target=self._connect, name="swarm-connect", daemon=True)
        self._connect_thread.start()

    @rpc
    def stop(self) -> None:
        if self.fleet is not None:
            self.fleet.close()
        super().stop()

    def _connect(self) -> None:
        links = list(self.config.connections) or default_connections(self.config.count, self.config.base_port)
        fleet = Fleet(links, max_speed=self.config.max_speed)
        ok, message = fleet.connect()
        self._connect_message = message
        if ok:
            self.fleet = fleet
            logger.info(f"Swarm: {message}")
        else:
            fleet.close()
            logger.error(f"Swarm: {message}")

    # ---- helpers ---------------------------------------------------------------

    def _not_ready(self) -> str | None:
        if self.fleet is None:
            if self._connect_thread is not None and self._connect_thread.is_alive():
                return "Still connecting to the drones. Try again in a few seconds."
            return f"Not connected to the drones. {self._connect_message} Use swarm_connect to retry."
        return None

    def _not_flying(self) -> str | None:
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        if not self.fleet.flying():
            return "The drones are on the ground. Use swarm_takeoff first."
        return None

    def _report(self, lead: str, wait: bool = True) -> str:
        """Wait briefly for the drones to reach their targets, then describe the real state."""
        assert self.fleet is not None
        arrived = self.fleet.wait_until_settled(_SETTLE_WAIT_S) if wait else True
        note = "" if arrived else " Still moving into place; call swarm_status to check."
        return f"{lead}{note}\n{self.fleet.status_text()}"

    def _too_far(self, north: float, east: float) -> str | None:
        dist = geo.distance(0.0, 0.0, north, east)
        if dist > self.config.max_range:
            return (
                f"Refused: that is {dist:.0f} m from the takeoff area and the limit is "
                f"{self.config.max_range:.0f} m."
            )
        return None

    # ---- skills ------------------------------------------------------------------

    @skill
    def swarm_connect(self) -> str:
        """Connect (or reconnect) to the drones. Only needed if a skill says the swarm is not connected."""
        if self.fleet is not None:
            return "Already connected.\n" + self.fleet.status_text()
        if self._connect_thread is not None and self._connect_thread.is_alive():
            return "Still connecting. Try again in a few seconds."
        self._connect()
        return self._connect_message

    @skill
    def swarm_status(self) -> str:
        """Report every drone's real position, altitude, flight mode and battery, how close the
        closest two drones are, and what the swarm is doing. Use this instead of guessing."""
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        return self.fleet.status_text()

    @skill
    def swarm_takeoff(self, altitude: float = 10.0, step: float = 3.0) -> str:
        """Arm all drones and climb. Each drone gets its own altitude layer: drone 1 at
        `altitude`, drone 2 `step` metres higher, drone 3 another `step` higher.

        Args:
            altitude: height of the lowest drone in metres (2 to 120)
            step: height difference between one drone and the next in metres (use 2 or more)
        """
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        layers = altitude_layers.stacked(float(altitude), float(step), self.fleet.count)
        ok, warning = altitude_layers.check(layers, self.fleet.count)
        if not ok:
            return f"Refused: {warning}"
        ok, message = self.fleet.takeoff(layers)
        if not ok:
            return f"Takeoff failed: {message}\n{self.fleet.status_text()}"
        lead = "Airborne." + (f" {warning}" if warning else "")
        return f"{lead}\n{self.fleet.status_text()}"

    @skill
    def swarm_formation(self, shape: str = "vee", spacing: float = 6.0, heading: float = 0.0) -> str:
        """Put the drones into a formation around where the group is now. The formation
        then moves with swarm_move and turns with swarm_turn.

        Shapes: line (side by side), column (nose to tail), vee (drone 1 at the point),
        echelon (diagonal), ring (evenly round a circle; three drones make a triangle),
        x (drone 1 in the centre, others on diagonal arms; a full X needs five drones).

        Args:
            shape: one of line, column, vee, echelon, ring, x
            spacing: metres between neighbouring drones (3 to 50)
            heading: compass direction the formation faces, in degrees (0 north, 90 east)
        """
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        shape = shape.strip().lower()
        if shape not in SHAPES:
            return f"Unknown shape '{shape}'. Choose from: {', '.join(SHAPES)}."
        if not _MIN_SPACING_M <= spacing <= _MAX_SPACING_M:
            return f"Refused: spacing must be {_MIN_SPACING_M:g} to {_MAX_SPACING_M:g} m."
        self.fleet.set_behavior(Formation(shape, float(spacing), float(heading)))
        return self._report(f"Forming '{shape}' with {spacing:g} m spacing, facing {heading % 360:.0f}.")

    @skill
    def swarm_move(self, north: float = 0.0, east: float = 0.0) -> str:
        """Move the whole group by a distance, keeping its shape. In a formation the formation
        moves; in follow-the-leader the leader moves and the others trail it. Use negative
        numbers for south and west.

        Args:
            north: metres to move north (negative = south)
            east: metres to move east (negative = west)
        """
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        behavior = self.fleet.behavior
        if isinstance(behavior, Formation):
            goal = (behavior.center_goal[0] + north, behavior.center_goal[1] + east)
        elif isinstance(behavior, FollowLeader):
            goal = (behavior.goal[0] + north, behavior.goal[1] + east)
        else:
            return "Nothing to move: start swarm_formation or swarm_follow_leader first."
        refused = self._too_far(*goal)
        if refused:
            return refused
        if isinstance(behavior, Formation):
            behavior.move_to(*goal)
            speed = behavior.speed
        else:
            behavior.lead_to(*goal)
            speed = behavior.speed
        eta = geo.distance(0.0, 0.0, north, east) / max(speed, 0.1)
        if eta > _SETTLE_WAIT_S:
            return (
                f"Moving {north:+g} m north, {east:+g} m east; about {eta:.0f} s. "
                f"Call swarm_status to follow progress.\n{self.fleet.status_text()}"
            )
        time.sleep(min(eta, _SETTLE_WAIT_S))
        return self._report(f"Moved {north:+g} m north, {east:+g} m east.")

    @skill
    def swarm_turn(self, heading: float = 0.0) -> str:
        """Turn the formation to face a compass direction. The drones swing round the centre
        and all noses point the new way. Only works in a formation.

        Args:
            heading: compass direction in degrees (0 north, 90 east, 180 south, 270 west)
        """
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if not isinstance(self.fleet.behavior, Formation):
            return "Not in a formation. Use swarm_formation first."
        self.fleet.behavior.turn_to(float(heading))
        return self._report(f"Formation turned to face {heading % 360:.0f}.")

    @skill
    def swarm_follow_leader(self, leader: int = 1, gap: float = 6.0) -> str:
        """Switch to follow-the-leader: one drone leads and the others line up behind it,
        tracking where it actually is. Then use swarm_move to send the leader somewhere.

        Args:
            leader: which drone leads (1, 2 or 3)
            gap: metres between each drone and the one in front (3 to 50)
        """
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if not 1 <= int(leader) <= self.fleet.count:
            return f"Refused: leader must be between 1 and {self.fleet.count}."
        if not _MIN_SPACING_M <= gap <= _MAX_SPACING_M:
            return f"Refused: gap must be {_MIN_SPACING_M:g} to {_MAX_SPACING_M:g} m."
        self.fleet.set_behavior(FollowLeader(int(leader) - 1, float(gap)))
        return self._report(f"Drone {int(leader)} is leading; the others follow {gap:g} m apart.")

    @skill
    def swarm_set_altitudes(self, altitude: float = 10.0, step: float = 3.0) -> str:
        """Give every drone its own height: drone 1 at `altitude`, each next drone `step`
        metres higher. Use a negative step to stack them downward instead. This applies to
        whatever the swarm is doing (formation, following, orbiting).

        Args:
            altitude: height of drone 1 in metres (2 to 120)
            step: height difference from one drone to the next, in metres
        """
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        layers = altitude_layers.stacked(float(altitude), float(step), self.fleet.count)
        return self._apply_altitudes(layers)

    @skill
    def swarm_set_drone_altitude(self, drone: int = 1, altitude: float = 10.0) -> str:
        """Change the height of one drone and leave the others where they are.

        Args:
            drone: which drone (1, 2 or 3)
            altitude: its new height in metres (2 to 120)
        """
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        if not 1 <= int(drone) <= self.fleet.count:
            return f"Refused: drone must be between 1 and {self.fleet.count}."
        layers = list(self.fleet.altitudes)
        layers[int(drone) - 1] = float(altitude)
        return self._apply_altitudes(layers)

    def _apply_altitudes(self, layers: list[float]) -> str:
        assert self.fleet is not None
        ok, warning = altitude_layers.check(layers, self.fleet.count)
        if not ok:
            return f"Refused: {warning}"
        self.fleet.set_altitudes(layers)
        lead = "Altitude layers set to " + ", ".join(f"{a:g} m" for a in layers) + "."
        if warning:
            lead += " " + warning
        return self._report(lead, wait=self.fleet.flying())

    @skill
    def swarm_orbit(
        self,
        north: float = 0.0,
        east: float = 0.0,
        radius: float = 25.0,
        laps: float = 1.0,
        speed: float = 2.5,
        clockwise: bool = True,
    ) -> str:
        """Circle a point, such as a building, with the drones spread evenly round the circle,
        each at its own altitude layer and every nose pointed at the centre. The drones first
        fly to the circle, then the circle starts turning.

        The centre is given in metres from where drone 1 took off. Choose a radius larger
        than the building.

        Args:
            north: centre of the circle, metres north of drone 1's takeoff point
            east: centre of the circle, metres east of drone 1's takeoff point
            radius: radius of the circle in metres (at least 5)
            laps: how many times to go round before stopping
            speed: speed along the circle in m/s
            clockwise: True for clockwise seen from above, False for counter-clockwise
        """
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if radius < MIN_RADIUS_M:
            return f"Refused: radius must be at least {MIN_RADIUS_M:g} m."
        refused = self._too_far(abs(north) + radius, abs(east) + radius)
        if refused:
            return refused
        speed = max(0.5, min(float(speed), self.fleet.max_speed - 1.0))
        orbit = Orbit((float(north), float(east)), float(radius), speed, float(laps), bool(clockwise))
        self.fleet.set_behavior(orbit)
        lap_time = 2 * 3.14159 * radius / speed
        return (
            f"Joining a {radius:g} m circle round {north:+g} m north, {east:+g} m east. "
            f"{laps:g} lap(s) at {speed:g} m/s take about {lap_time * laps:.0f} s once all drones are on the circle. "
            f"Call swarm_status to follow progress.\n{self.fleet.status_text()}"
        )

    @skill
    def swarm_hold(self) -> str:
        """Stop and hover: every drone holds its current place at its own altitude layer."""
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        self.fleet.set_behavior(Hold(use_actual_position=True))
        return self._report("Holding position.", wait=False)

    @skill
    def swarm_return_home(self) -> str:
        """Fly every drone back above its own takeoff point, keeping the altitude layers on
        the way, then land them all."""
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        home = GoHome()
        self.fleet.set_behavior(home)

        def _land_when_home() -> None:
            deadline = time.monotonic() + 300.0
            while time.monotonic() < deadline:
                if self.fleet is None or self.fleet.behavior is not home:
                    return  # the user asked for something else in the meantime
                if home.finished():
                    time.sleep(2.0)
                    self.fleet.land()
                    return
                time.sleep(0.2)

        self._home_thread = threading.Thread(target=_land_when_home, name="swarm-home", daemon=True)
        self._home_thread.start()
        return "Returning home; the drones will land when they arrive. Call swarm_status to check.\n" + self.fleet.status_text()

    @skill
    def swarm_land(self) -> str:
        """Land every drone where it is now."""
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        ok, message = self.fleet.land()
        return f"{message}\n{self.fleet.status_text()}" if ok else f"Landing problem: {message}\n{self.fleet.status_text()}"
