"""SwarmFleetModule: the one module that talks to the drones.

It owns the `Fleet` (the MAVLink links and the 20 Hz control loop) and is the
only module that ever sends a setpoint. Everything else in the swarm reaches
the drones through it, in the three ways DimOS modules can talk:

  Out streams   `swarm_state` (a snapshot of the whole swarm, five times a second)
                and `gps_location` (the GPS position of the middle of the group,
                once a second). Any module with a matching `In` receives them.
                Four more exist to be looked at: `drone_poses`, `drone_targets`,
                `drone_gps` and `swarm_events` use DimOS's own message types, so
                DimOS's viewer (Rerun) draws them and `dimos topic echo` prints them.
  RPCs          the `fleet_*` methods, which the behaviour modules call through
                `SwarmFleetSpec` to start a formation, an orbit and so on.
  Skills        the whole-fleet actions the agent calls directly: connect, take
                off, land, hold, return home, move, status.

Why one module owns all the drones, instead of one module per drone: something
has to compute where three aircraft go on the same clock, and only one writer
may send setpoints to an aircraft. The control loop is that one place.
"""
from __future__ import annotations

import math
import threading
import time
from typing import Any

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.mapping.models import LatLon
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.std_msgs.String import String
from dimos.utils.logging_config import setup_logger

from .. import altitude_layers, geo
from ..behaviors import SHAPES, FollowLeader, Formation, GoHome, Hold, Orbit
from ..behaviors.formation import upright_heights
from ..behaviors.follow_leader import LAYOUTS
from ..behaviors.orbit import MIN_RADIUS_M
from ..fleet import Fleet, default_connections
from ..messages import DroneSnapshot, SwarmState

logger = setup_logger()

MIN_SPACING_M = 3.0
MAX_SPACING_M = 50.0
PLANES = {"vertical": False, "horizontal": True, "stacked": False, "level": True}   # name -> all at one height?
UPRIGHT = ("upright", "wall")   # the shape stands in one vertical plane, facing the heading
LEVEL_MIN_SPACING_M = 4.0   # at one height, drones closer than this risk the proximity safety stop
CLEARANCE_M = 5.0        # the lowest drone stays at least this far above the tallest thing around
MAX_TALLEST_M = 300.0
SETTLE_WAIT_S = 3.0      # how long a skill waits for the drones before answering; flying carries on afterwards
_STATE_HZ = 5.0


class SwarmFleetConfig(ModuleConfig):
    count: int = 3                    # number of drones
    base_port: int = 14540            # drone N listens on base_port + (N - 1)
    connections: list[str] = []       # explicit MAVLink links; overrides count/base_port
    max_speed: float = 4.0            # m/s, hard limit on how fast any drone is asked to move
    max_range: float = 1000.0         # m, nothing is sent further than this from the origin
    connect_wait_s: float = 0.0       # keep trying to reach the drones this long (a simulator started with DimOS takes a while)
    simulation: bool = True           # a simulator cannot show the drones what is around them, so the user is asked


class SwarmFleetModule(Module):
    """Owns every drone. Publishes the swarm's state; accepts commands as RPCs and skills."""

    dedicated_worker = True   # the control loop should not share a process with anything else

    config: SwarmFleetConfig

    # Outputs
    swarm_state: Out[SwarmState]   # the whole swarm, five times a second
    gps_location: Out[LatLon]      # GPS of the middle of the group, once a second
    # For viewing. Standard DimOS message types, so the Rerun bridge can draw them.
    drone_poses: Out[PoseArray]    # where each drone is: frame "world", x east, y north, z up, metres
    drone_targets: Out[PoseArray]  # where each drone is told to be, same frame
    drone_gps: Out[PoseArray]      # frame "wgs84": x longitude, y latitude (degrees), z metres above sea level
    swarm_events: Out[String]      # behaviour changes and safety stops, as text

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.fleet: Fleet | None = None
        self._connect_message = "Not connected yet."
        self._connect_thread: threading.Thread | None = None
        self._home_thread: threading.Thread | None = None
        self._publishing = False
        self._last_activity = ""
        self._last_event = ""
        self._tallest: float | None = None   # the user's answer: tallest point in the area, metres

    # ---- lifecycle -----------------------------------------------------------

    @rpc
    def start(self) -> None:
        super().start()
        self._publishing = True
        threading.Thread(target=self._publish_loop, name="swarm-publish", daemon=True).start()
        # Connect in the background so DimOS does not wait on the simulator.
        self._connect_thread = threading.Thread(target=self._connect, name="swarm-connect", daemon=True)
        self._connect_thread.start()

    @rpc
    def stop(self) -> None:
        self._publishing = False
        if self.fleet is not None:
            self.fleet.close()
        super().stop()

    def _connect(self) -> None:
        links = list(self.config.connections) or default_connections(self.config.count, self.config.base_port)
        deadline = time.monotonic() + max(0.0, float(self.config.connect_wait_s))
        while True:
            fleet = Fleet(links, max_speed=self.config.max_speed)
            ok, message = fleet.connect()
            self._connect_message = message
            if ok:
                self.fleet = fleet
                # Apply the tallest point only after the fleet is visible to swarm_set_tallest_point: an answer
                # given while we were connecting is then applied by one of the two, never missed by both.
                tallest = getattr(self, "_tallest", None)
                if tallest is not None:
                    fleet.floor_m = tallest + CLEARANCE_M
                logger.info(f"Swarm: {message}")
                return
            fleet.close()
            if time.monotonic() >= deadline:
                logger.error(f"Swarm: {message}")
                return
            self._connect_message = f"{message} Waiting for the simulator to start."
            time.sleep(3.0)

    # ---- the Out streams --------------------------------------------------------

    def _publish_loop(self) -> None:
        """Publish `swarm_state` at 5 Hz and `gps_location` at 1 Hz, for as long as the module runs."""
        tick = 0
        while self._publishing:
            try:
                state = self._snapshot()
                self.swarm_state.publish(state)
                if tick % int(_STATE_HZ) == 0 and state.center is not None:
                    self.gps_location.publish(LatLon(lat=state.center[0], lon=state.center[1]))
                self._publish_view()
            except Exception as exc:  # a publishing hiccup must never disturb the flying
                logger.debug(f"Swarm: could not publish state: {exc!r}")
            tick += 1
            time.sleep(1.0 / _STATE_HZ)

    def _publish_view(self) -> None:
        """Publish the four streams that exist to be looked at (see dimos_swarm/rerun_view.py)."""
        fleet = self.fleet
        if fleet is None or fleet.origin is None:
            return
        actual, wanted, gps = [], [], []
        for i, link in enumerate(fleet.links):
            s = link.state
            north, east, alt = fleet.position(i)
            # A compass heading runs clockwise from north; the viewer's angle runs
            # anticlockwise from east. Same direction, different convention.
            yaw = math.radians(90.0 - s.heading)
            turn = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
            actual.append(Pose(east, north, alt, *turn))
            ref = fleet.refs[i]
            if ref.streaming:
                wanted.append(Pose(ref.east, ref.north, ref.alt, *turn))
            else:
                wanted.append(Pose(east, north, alt, *turn))   # on the ground: nothing is being asked of it
            if s.lat is not None and s.lon is not None:
                gps.append(Pose(s.lon, s.lat, s.amsl_alt or 0.0, *turn))
        self.drone_poses.publish(PoseArray(Header("world"), actual))
        self.drone_targets.publish(PoseArray(Header("world"), wanted))
        if len(gps) == len(actual):
            self.drone_gps.publish(PoseArray(Header("wgs84"), gps))
        # Events: say it once when the kind of behaviour changes, and pass on every safety event.
        kind = fleet.behavior.name if fleet.behavior is not None else fleet.activity()
        if kind != self._last_activity:
            self._last_activity = kind
            self.swarm_events.publish(String(f"now: {fleet.activity()}"))
        events = list(fleet.events)   # the fleet keeps only its latest 20, so go by content, not by count
        fresh = events[events.index(self._last_event) + 1:] if self._last_event in events else events
        for event in fresh:
            self.swarm_events.publish(String(event))
        if events:
            self._last_event = events[-1]

    def _snapshot(self) -> SwarmState:
        fleet = self.fleet
        if fleet is None or fleet.origin is None:
            return SwarmState(
                stamp=time.time(), connected=False, flying=False, settled=False,
                behavior="not connected", text=self._not_ready() or "Not connected.",
            )
        drones = []
        for i, link in enumerate(fleet.links):
            s = link.state
            north, east, alt = fleet.position(i)
            drones.append(
                DroneSnapshot(
                    number=i + 1, north=north, east=east, altitude=alt, heading=s.heading,
                    lat=s.lat, lon=s.lon, armed=s.armed, mode=s.mode_name, battery_pct=s.battery_pct,
                    gps_fix=s.gps_fix_name, satellites=s.satellites,
                )
            )
        return SwarmState(
            stamp=time.time(),
            connected=True,
            flying=fleet.flying(),
            settled=fleet.settled(),
            behavior=fleet.activity(),
            altitudes=list(fleet.altitudes),
            drones=drones,
            origin=fleet.origin,
            center=fleet.to_lat_lon(*fleet.center()),
            events=list(fleet.events[-5:]),
            text=fleet.status_text(),
            gps_text=fleet.gps_text(),
            max_range=self.config.max_range,
        )

    # ---- helpers ---------------------------------------------------------------

    def _not_ready(self) -> str | None:
        if self.fleet is None:
            if self._connect_thread is not None and self._connect_thread.is_alive():
                return "Not ready: still connecting to the drones. Try again in a few seconds."
            return f"Not ready: not connected to the drones. {self._connect_message} Use swarm_connect to retry."
        return None

    def _simulation(self) -> bool:
        config = getattr(self, "config", None)
        return bool(getattr(config, "simulation", False))

    def _need_tallest(self) -> str | None:
        """In a simulation nothing tells the drones what is around them, so the user has to."""
        if self._simulation() and getattr(self, "_tallest", None) is None:
            return (
                "Refused: this is a simulation, so the drones cannot see what is around them. Ask the user: "
                "\"What is the tallest point in the area (a building, tree, tower or hill), in metres?\" Then call "
                "swarm_set_tallest_point with their answer (0 if there is nothing tall) and try again."
            )
        return None

    def _clearance_problem(self, lowest: float) -> str | None:
        """Is the lowest height at least CLEARANCE_M above the tallest point the user named?"""
        tallest = getattr(self, "_tallest", None)
        if tallest is None:
            return None
        need = tallest + CLEARANCE_M
        if lowest + 1e-6 < need:
            return (
                f"Refused: the tallest point in the area is {tallest:g} m, so the lowest drone must stay at least "
                f"{need:g} m up ({CLEARANCE_M:g} m clear of it), and this asks for {lowest:g} m. "
                f"Use {need:g} m or more, or tell me if the tallest point is lower."
            )
        return None

    def _not_flying(self) -> str | None:
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        if not self.fleet.flying():
            return "Not ready: the drones are on the ground. Use swarm_takeoff first."
        return None

    def _too_far(self, north: float, east: float, margin: float = 0.0) -> str | None:
        dist = geo.distance(0.0, 0.0, north, east) + margin
        if dist > self.config.max_range:
            return (
                f"Refused: that is {dist:.0f} m from the takeoff area and the limit is "
                f"{self.config.max_range:.0f} m."
            )
        return None

    def _report(self, lead: str, wait: bool = True) -> str:
        """Wait briefly for the drones to reach their targets, then describe the real state."""
        assert self.fleet is not None
        arrived = self.fleet.wait_until_settled(SETTLE_WAIT_S) if wait else True
        note = "" if arrived else " Still moving into place; call swarm_status to check."
        return f"{lead}{note}\n{self.fleet.status_text()}"

    # ---- RPCs for the behaviour modules (see spec.py) ------------------------------

    @rpc
    def fleet_state(self) -> SwarmState:
        """The current snapshot, for a module that has not received one on the stream yet."""
        return self._snapshot()

    @rpc
    def fleet_formation(self, shape: str, spacing: float, heading: float, plane: str = "", altitude: float = 0.0) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if shape not in SHAPES:
            return f"Refused: unknown shape '{shape}'. Choose from: {', '.join(SHAPES)}."
        if not MIN_SPACING_M <= spacing <= MAX_SPACING_M:
            return f"Refused: spacing must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        plane = str(plane).strip().lower()
        if plane in UPRIGHT:
            return self._formation_upright(shape, float(spacing), float(heading), float(altitude))
        if plane not in PLANES:
            return (
                "Refused: ask the user first: horizontal or vertical? HORIZONTAL means all drones at one "
                "height, spread out flat (the shape is seen from above). VERTICAL means each drone at its own "
                "height (the shape is seen from the side). Then call swarm_formation again with "
                "plane='horizontal' or plane='vertical'. If the user wants the shape standing up in the air "
                "like a wall (a triangle with one drone on top), that is plane='upright': no question needed."
            )
        if altitude and not altitude_layers.MIN_ALTITUDE_M <= altitude <= altitude_layers.MAX_ALTITUDE_M:
            return f"Refused: altitude must be {altitude_layers.MIN_ALTITUDE_M:g} to {altitude_layers.MAX_ALTITUDE_M:g} m."
        if altitude:
            low = self._clearance_problem(float(altitude))
            if low:
                return low
        level = PLANES[plane]
        if level and spacing < LEVEL_MIN_SPACING_M:
            return (
                f"Refused: a horizontal formation needs at least {LEVEL_MIN_SPACING_M:g} m between drones, because at one "
                "height the proximity safety stop fires when two drones come within about 2 m."
            )
        self.fleet.form(Formation(shape, float(spacing), float(heading)), level, float(altitude) or None)
        if not level:
            return f"Forming '{shape}', vertical (each drone at its own height), with {spacing:g} m spacing, facing {heading % 360:.0f}."
        return (
            f"Forming '{shape}', horizontal (all at one height), with {spacing:g} m spacing, facing {heading % 360:.0f}. The drones fly to their "
            "places at separate heights first and come to one height once everyone has arrived, so this takes "
            "a little longer. Other commands can be given meanwhile and cancel the levelling."
        )

    def _formation_upright(self, shape: str, spacing: float, heading: float, altitude: float) -> str:
        """A shape standing in one vertical plane facing `heading`: heights from the shape, nobody ahead or behind."""
        assert self.fleet is not None
        if spacing < LEVEL_MIN_SPACING_M:
            return (
                f"Refused: an upright formation needs at least {LEVEL_MIN_SPACING_M:g} m between drones, because drones "
                "at the same height (the base) come within about 2 m of the proximity safety stop."
            )
        ups = upright_heights(shape, self.fleet.count, spacing)
        if altitude and not altitude_layers.MIN_ALTITUDE_M <= altitude <= altitude_layers.MAX_ALTITUDE_M:
            return f"Refused: altitude must be {altitude_layers.MIN_ALTITUDE_M:g} to {altitude_layers.MAX_ALTITUDE_M:g} m."
        base = altitude or max(altitude_layers.MIN_ALTITUDE_M + 1.0, min(self.fleet.altitudes))
        low = self._clearance_problem(base)
        if low:
            return low
        final = [round(base + u, 2) for u in ups]
        if max(final) > altitude_layers.MAX_ALTITUDE_M:
            return (f"Refused: standing upright the top drone would be at {max(final):g} m, above the "
                    f"{altitude_layers.MAX_ALTITUDE_M:g} m ceiling. Give a lower altitude or a smaller spacing.")
        self.fleet.form_upright(Formation(shape, spacing, heading, upright=True), final)
        return (
            f"Forming '{shape}' standing upright, facing {heading % 360:.0f}, {spacing:g} m spacing: all drones in one vertical plane, "
            f"heights {', '.join(f'{a:g}' for a in final)} m (drone 1 is drone number 1 in that list). The drones fly to their places "
            "at separate heights first and go to these heights once everyone has arrived, so this takes a little longer."
        )

    @rpc
    def fleet_turn(self, heading: float) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if not isinstance(self.fleet.behavior, Formation):
            return "Refused: not in a formation. Use swarm_formation first."
        self.fleet.behavior.turn_to(float(heading))
        return f"Formation turning to face {heading % 360:.0f}."

    @rpc
    def fleet_move_by(self, north: float, east: float) -> str:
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
            return "Refused: nothing to move. Start swarm_formation or swarm_follow_leader first."
        refused = self._too_far(*goal)
        if refused:
            return refused
        what = self.fleet.go_to(*goal)
        return f"Moving {what} {north:+g} m north, {east:+g} m east."

    @rpc
    def fleet_go_to(self, north: float, east: float, speed: float) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        refused = self._too_far(north, east)
        if refused:
            return refused
        dist = geo.distance(*self.fleet.center(), north, east)
        what = self.fleet.go_to(north, east)
        behavior = self.fleet.behavior
        if speed > 0 and isinstance(behavior, (Formation, FollowLeader)):
            behavior.speed = max(0.5, min(float(speed), self.fleet.max_speed - 1.0))
        cruise = getattr(behavior, "speed", 2.5)
        return f"Sending {what} {dist:.0f} m at {cruise:g} m/s, about {dist / cruise:.0f} s."

    @rpc
    def fleet_follow(self, leader: int, gap: float, layout: str) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if not 1 <= int(leader) <= self.fleet.count:
            return f"Refused: leader must be between 1 and {self.fleet.count}."
        if not MIN_SPACING_M <= gap <= MAX_SPACING_M:
            return f"Refused: gap must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        if layout not in LAYOUTS:
            return f"Refused: unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}."
        try:
            behavior = FollowLeader(int(leader) - 1, float(gap), layout=layout)
            self.fleet.set_behavior(behavior)
        except ValueError as error:
            return f"Refused: {error}"
        return (
            f"Drone {int(leader)} is leading; the others fly its path in a '{layout}' layout, "
            f"{gap:g} m between neighbours."
        )

    @rpc
    def fleet_follow_layout(self, layout: str, gap: float) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        behavior = self.fleet.behavior
        if not isinstance(behavior, FollowLeader):
            return "Refused: not following a leader. Use swarm_follow_leader first."
        if layout not in LAYOUTS:
            return f"Refused: unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}."
        if not MIN_SPACING_M <= gap <= MAX_SPACING_M:
            return f"Refused: gap must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        try:
            with self.fleet._lock:
                behavior.set_layout(layout, float(gap))
        except ValueError as error:
            return f"Refused: {error}"
        return f"Followers moving to a '{layout}' layout, {gap:g} m between neighbours."

    @rpc
    def fleet_follow_slot(self, drone: int, behind: float, right: float) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        behavior = self.fleet.behavior
        if not isinstance(behavior, FollowLeader):
            return "Refused: not following a leader. Use swarm_follow_leader first."
        if not -MAX_SPACING_M <= behind <= 2 * MAX_SPACING_M or not -MAX_SPACING_M <= right <= MAX_SPACING_M:
            return f"Refused: keep the offsets within {MAX_SPACING_M:g} m sideways and {2 * MAX_SPACING_M:g} m back."
        try:
            with self.fleet._lock:
                behavior.set_slot(int(drone) - 1, float(behind), float(right))
        except ValueError as error:
            return f"Refused: {error}"
        side = "right" if right >= 0 else "left"
        place = f"{abs(behind):g} m {'behind' if behind >= 0 else 'ahead of'} the leader's path"
        return f"Drone {int(drone)} now flies {place}, {abs(right):g} m to the {side}."

    @rpc
    def fleet_set_altitudes(self, altitudes: list[float]) -> str:
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        ok, warning = altitude_layers.check(list(altitudes), self.fleet.count)
        if not ok:
            return f"Refused: {warning}"
        low = self._clearance_problem(min(float(a) for a in altitudes))
        if low:
            return low
        blocker = self.fleet.level_blocker([float(a) for a in altitudes])
        if blocker:
            return f"Refused: not now, {blocker}."
        self.fleet.set_altitudes([float(a) for a in altitudes])
        lead = "Altitude layers set to " + ", ".join(f"{a:g} m" for a in altitudes) + "."
        if altitude_layers.shares_height([float(a) for a in altitudes]):
            warning = (
                "The drones will share one height. That is safe only while they hold this shape or keep circling; "
                "any other command separates them again first."
            )
        return f"{lead} {warning}".strip()

    @rpc
    def fleet_orbit(
        self,
        north: float,
        east: float,
        radius: float,
        laps: float,
        speed: float,
        clockwise: bool,
        climb_first: list[float] | None = None,
    ) -> str:
        problem = self._not_flying()
        if problem:
            return problem
        assert self.fleet is not None
        if radius < MIN_RADIUS_M:
            return f"Refused: radius must be at least {MIN_RADIUS_M:g} m."
        refused = self._too_far(north, east, margin=radius)
        if refused:
            return refused
        if laps < 0:
            return "Refused: laps cannot be negative. Use 0 to circle until told to stop."
        speed = max(0.5, min(float(speed), self.fleet.max_speed - 1.0))
        orbit = Orbit((float(north), float(east)), float(radius), speed, float(laps), bool(clockwise))
        if climb_first:
            ok, warning = altitude_layers.check([float(a) for a in climb_first], self.fleet.count)
            if not ok:
                return f"Refused: {warning}"
            low = self._clearance_problem(min(float(a) for a in climb_first))
            if low:
                return low
            self.fleet.climb_then([float(a) for a in climb_first], orbit)
        else:
            self.fleet.set_behavior(orbit)
        lap_time = 2 * math.pi * radius / speed
        centre = geo.format_lat_lon(*self.fleet.to_lat_lon(north, east))
        how_long = (
            "They keep circling until told otherwise."
            if laps <= 0
            else f"{laps:g} lap(s) at {speed:g} m/s take about {lap_time * laps:.0f} s once all drones are on the circle."
        )
        return f"Joining a {radius:g} m circle round {north:+.0f} m north, {east:+.0f} m east (GPS {centre}). {how_long}"

    # ---- skills: whole-fleet actions -----------------------------------------------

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
        """Report every drone's real position, altitude, flight mode, battery and GPS coordinate,
        how close the closest two drones are, and what the swarm is doing. Use this instead of guessing."""
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        return self.fleet.status_text()

    @skill
    def swarm_wait(self, seconds: float = 30.0) -> str:
        """Wait until every drone has arrived (or the time is up), then report where they are.
        Use this ONLY between two steps of one request where the second step needs the first
        finished (for example "go 40 m north, then orbit"). Never as the last step of a request,
        and never while an orbit is meant to keep going: the user cannot give new commands while
        this runs. It returns as soon as the drones have arrived.

        Args:
            seconds: the longest to wait, in seconds (1 to 60)
        """
        problem = self._not_ready()
        if problem:
            return problem
        assert self.fleet is not None
        arrived = self.fleet.wait_until_settled(max(1.0, min(float(seconds), 60.0)))
        note = "Arrived." if arrived else "Not there yet; call swarm_wait again or swarm_status."
        return f"{note}\n{self.fleet.status_text()}"

    @skill
    def swarm_set_tallest_point(self, height: float = -1.0) -> str:
        """Record the tallest point in the area (a building, tree, tower or hill), in metres above where the
        drones start. In a simulation the drones cannot see obstacles, so ASK THE USER for this before the first
        takeoff; never guess it. The swarm then refuses any height within 5 m of it.

        Args:
            height: metres above the takeoff ground (0 to 300); 0 if there is nothing taller than the drones' start
        """
        height = float(height)
        if not 0.0 <= height <= MAX_TALLEST_M:
            return (
                f"Refused: the tallest point must be between 0 and {MAX_TALLEST_M:g} m. "
                "Ask the user for the number; do not guess it."
            )
        self._tallest = height
        need = height + CLEARANCE_M
        if self.fleet is not None:
            self.fleet.floor_m = need
        note = ""
        if self.fleet is not None and self.fleet.flying():
            low = min(self.fleet.altitudes)
            if low + 1e-6 < need:
                note = (
                    f" Warning: the lowest drone is set to {low:g} m, below that. Raise the heights "
                    f"with swarm_set_altitudes (at least {need:g} m)."
                )
        return f"Tallest point recorded: {height:g} m. The lowest drone must stay at least {need:g} m up.{note}"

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
        asked = self._need_tallest()
        if asked:
            return asked
        layers = altitude_layers.stacked(float(altitude), float(step), self.fleet.count)
        ok, warning = altitude_layers.check(layers, self.fleet.count)
        if not ok:
            return f"Refused: {warning}"
        low = self._clearance_problem(min(layers))
        if low:
            return low
        ok, message = self.fleet.takeoff(layers)
        if not ok:
            return f"Takeoff failed: {message}\n{self.fleet.status_text()}"
        lead = "Airborne." + (f" {warning}" if warning else "")
        return f"{lead}\n{self.fleet.status_text()}"

    @skill
    def swarm_move(self, north: float = 0.0, east: float = 0.0) -> str:
        """Move the whole group by a distance, keeping its shape. In a formation the formation
        moves; in follow-the-leader the leader moves and the others trail it. Use negative
        numbers for south and west.

        Args:
            north: metres to move north (negative = south)
            east: metres to move east (negative = west)
        """
        answer = self.fleet_move_by(float(north), float(east))
        if answer.startswith(("Refused:", "Not ready:")):
            return answer
        assert self.fleet is not None
        eta = geo.distance(0.0, 0.0, north, east) / 2.5
        return self._report(f"{answer} About {eta:.0f} s.")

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
            deadline = time.monotonic() + 900.0
            while time.monotonic() < deadline:
                if self.fleet is None or self.fleet.behavior is not home:
                    return  # the user asked for something else in the meantime
                if home.finished():
                    time.sleep(2.0)
                    if self.fleet.behavior is home:   # the user may have given another command during the pause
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


# Shapes are re-exported so the formation module validates against the same list the fleet flies.
__all__ = ["MAX_SPACING_M", "MIN_SPACING_M", "SHAPES", "SwarmFleetConfig", "SwarmFleetModule"]
