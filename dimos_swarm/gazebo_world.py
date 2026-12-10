"""A Gazebo world as plain data: the buildings in it, how tall they are, and whether a flight path clears them.

Why this exists: the swarm's rule in a simulation is "fly at least 5 m above the tallest thing around"
(`SwarmFleetModule.swarm_set_tallest_point`). With a Gazebo world the tallest thing is not a guess, it is written in
the world file. This module reads the file, answers the same question the swarm asks, and can check any planned
path (a formation slot, an orbit, a go-home line) against every building before a drone ever flies it.

It also writes the world: `swarm_city()` is the one place the buildings are listed, and `to_sdf()` turns the list
into the SDF file Gazebo loads (`worlds/swarm_city.sdf`, made by `scripts/make_world.py`). A test keeps the
committed file and this list in step.

Axes follow Gazebo: x is east, y is north, z is up. The swarm's own frame is (north, east), so a building at
`north=60, east=0` sits at SDF pose `0 60 z`. Drone 1 starts at the world origin, the others 3 m apart to the east.
Only upright boxes and cylinders are understood (nothing is tilted), which is all the generator writes.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

WORLDS_DIR = Path(__file__).resolve().parent.parent / "worlds"
CLEARANCE_M = 5.0        # the swarm's vertical margin over the tallest thing (same as SwarmFleetModule.CLEARANCE_M)
SIDE_MARGIN_M = 3.0      # how close to a wall a drone may be at the building's own height (GPS error + drone size)
_STEP_M = 0.5            # a path is checked every half metre


@dataclass(frozen=True)
class Obstacle:
    """One upright box or cylinder standing on the ground."""
    name: str
    kind: str                 # "box" or "cylinder"
    north: float              # metres north of the world origin (centre of the footprint)
    east: float
    height: float             # top of the thing, metres above the ground
    size_north: float = 0.0   # box: depth (y)
    size_east: float = 0.0    # box: width (x)
    radius: float = 0.0       # cylinder
    yaw_deg: float = 0.0      # box turned about the vertical (counter-clockwise seen from above, as in SDF)

    def horizontal_distance(self, north: float, east: float) -> float:
        """Metres from a point to the footprint's edge (0 when the point is over it)."""
        dn, de = north - self.north, east - self.east
        if self.kind == "cylinder":
            return max(0.0, math.hypot(dn, de) - self.radius)
        # Turn the point into the box's own axes, then measure to the rectangle.
        a = math.radians(self.yaw_deg)
        local_e = de * math.cos(a) + dn * math.sin(a)
        local_n = -de * math.sin(a) + dn * math.cos(a)
        out_e = max(abs(local_e) - self.size_east / 2.0, 0.0)
        out_n = max(abs(local_n) - self.size_north / 2.0, 0.0)
        return math.hypot(out_e, out_n)

    def reach_m(self) -> float:
        """Distance from the centre to the farthest corner."""
        if self.kind == "cylinder":
            return self.radius
        return math.hypot(self.size_east, self.size_north) / 2.0


@dataclass
class World:
    name: str
    obstacles: list[Obstacle] = field(default_factory=list)
    lat: float = 47.397971          # PX4's own default start, Zurich
    lon: float = 8.546164
    elevation: float = 489.4

    # ---- what is there -----------------------------------------------------------------

    def tallest(self) -> Obstacle | None:
        return max(self.obstacles, key=lambda o: o.height, default=None)

    def tallest_height(self) -> float:
        top = self.tallest()
        return top.height if top else 0.0

    def tallest_text(self) -> str:
        top = self.tallest()
        if top is None:
            return f"World '{self.name}' has no buildings."
        return (f"The tallest thing in world '{self.name}' is '{top.name}': {top.height:g} m, "
                f"{top.north:g} m north and {top.east:g} m east of the world origin.")

    # ---- is a point or path clear ------------------------------------------------------

    def point_problem(self, north: float, east: float, alt: float,
                      vertical: float = CLEARANCE_M, side: float = SIDE_MARGIN_M) -> str:
        """Why a drone at this spot is too close to a building, or "" when it is clear.

        Clear means: above the building by `vertical` metres, or farther from its wall than `side` metres.
        """
        for ob in self.obstacles:
            gap = ob.horizontal_distance(north, east)
            if gap <= side and alt < ob.height + vertical:
                where = "inside" if gap == 0.0 else f"{gap:.1f} m from"
                return (f"{alt:g} m high is {where} '{ob.name}' ({ob.height:g} m tall); "
                        f"needs {ob.height + vertical:g} m or more, or {side:g} m of room.")
        return ""

    def path_problem(self, start: tuple[float, float, float], end: tuple[float, float, float],
                     vertical: float = CLEARANCE_M, side: float = SIDE_MARGIN_M) -> str:
        """The first building a straight flight from start to end gets too close to ("" when clear).

        Points are (north, east, altitude) in metres.
        """
        length = math.dist(start, end)
        steps = max(1, int(math.ceil(length / _STEP_M)))
        for k in range(steps + 1):
            t = k / steps
            p = tuple(a + (b - a) * t for a, b in zip(start, end))
            problem = self.point_problem(p[0], p[1], p[2], vertical, side)
            if problem:
                return f"{t * length:.0f} m along the path: {problem}"
        return ""

    def circle_problem(self, center: tuple[float, float], radius: float, alt: float,
                       vertical: float = CLEARANCE_M, side: float = SIDE_MARGIN_M) -> str:
        """The first building a full circle at one height gets too close to."""
        steps = max(24, int(math.ceil(2 * math.pi * radius / _STEP_M)))
        for k in range(steps):
            a = 2 * math.pi * k / steps
            problem = self.point_problem(center[0] + radius * math.cos(a), center[1] + radius * math.sin(a),
                                         alt, vertical, side)
            if problem:
                return f"{math.degrees(a):.0f} degrees round the circle: {problem}"
        return ""

    # ---- reading and writing the SDF ---------------------------------------------------

    @classmethod
    def from_sdf(cls, path: str | Path) -> "World":
        """Read the buildings out of a world file (static models made of one box or cylinder)."""
        root = ET.parse(str(path)).getroot()
        world = root.find("world")
        if world is None:
            raise ValueError(f"{path}: no <world> element.")
        out = cls(name=world.get("name", ""))
        sc = world.find("spherical_coordinates")
        if sc is not None:
            out.lat = float(sc.findtext("latitude_deg", out.lat))
            out.lon = float(sc.findtext("longitude_deg", out.lon))
            out.elevation = float(sc.findtext("elevation", out.elevation))
        for model in world.findall("model"):
            geometry = model.find("./link/collision/geometry")
            if geometry is None:
                continue
            x, y, z, _roll, _pitch, yaw = (float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split())
            name = model.get("name", "")
            box, cyl = geometry.find("box"), geometry.find("cylinder")
            if box is not None:
                sx, sy, sz = (float(v) for v in box.findtext("size", "0 0 0").split())
                out.obstacles.append(Obstacle(name, "box", north=y, east=x, height=z + sz / 2.0,
                                              size_north=sy, size_east=sx, yaw_deg=math.degrees(yaw)))
            elif cyl is not None:
                length = float(cyl.findtext("length", "0"))
                out.obstacles.append(Obstacle(name, "cylinder", north=y, east=x, height=z + length / 2.0,
                                              radius=float(cyl.findtext("radius", "0"))))
        return out

    def to_sdf(self) -> str:
        """The world file Gazebo loads: physics and sensor systems PX4 needs, a sun, the ground, the buildings."""
        parts = [_HEAD.format(name=self.name, lat=self.lat, lon=self.lon, elevation=self.elevation)]
        for ob in self.obstacles:
            parts.append(_model(ob))
        parts.append("  </world>\n</sdf>\n")
        return "".join(parts)


def swarm_city() -> World:
    """The test world: a few blocks north of the start, and one thin radio mast that is the tallest thing there.

    The mast is the point. A flight plan that only looks at the big buildings (42 m) would clear 47 m and then
    meet the 55 m mast, so "the tallest point" has to be answered for the whole area, not for what is in front.
    """
    return World(name="swarm_city", obstacles=[
        Obstacle("tower_a", "box", north=60, east=0, height=42, size_north=20, size_east=20),
        Obstacle("tower_b", "box", north=40, east=-45, height=28, size_north=15, size_east=25),
        Obstacle("block_c", "box", north=35, east=50, height=18, size_north=30, size_east=30),
        Obstacle("low_d", "box", north=90, east=25, height=12, size_north=15, size_east=15),
        Obstacle("tower_e", "box", north=95, east=-30, height=35, size_north=18, size_east=18),
        Obstacle("radio_mast", "cylinder", north=-40, east=70, height=55, radius=0.75),
    ])


def load(name: str) -> World:
    """A world by name from worlds/ ("swarm_city"), or from a path to an .sdf file."""
    path = Path(name)
    if not path.suffix:
        path = WORLDS_DIR / f"{name}.sdf"
    if not path.is_file():
        raise FileNotFoundError(f"World file not found: {path}")
    return World.from_sdf(path)


def _model(ob: Obstacle) -> str:
    z = ob.height / 2.0
    if ob.kind == "cylinder":
        geometry = f"<cylinder><radius>{ob.radius:g}</radius><length>{ob.height:g}</length></cylinder>"
    else:
        geometry = f"<box><size>{ob.size_east:g} {ob.size_north:g} {ob.height:g}</size></box>"
    return (
        f"    <model name='{ob.name}'>\n"
        f"      <static>true</static>\n"
        f"      <pose>{ob.east:g} {ob.north:g} {z:g} 0 0 {math.radians(ob.yaw_deg):g}</pose>\n"
        f"      <link name='link'>\n"
        f"        <collision name='collision'><geometry>{geometry}</geometry></collision>\n"
        f"        <visual name='visual'><geometry>{geometry}</geometry>\n"
        f"          <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>\n"
        f"        </visual>\n"
        f"      </link>\n"
        f"    </model>\n"
    )


# The world head follows PX4's own Tools/simulation/gz/worlds/default.sdf: the same physics step and the same
# systems (sensors, IMU, air pressure, GPS, magnetometer) PX4's Gazebo bridge reads from. NOT VERIFIED against a
# running Gazebo: this was written without one. Compare with default.sdf in your PX4 tree if it will not load.
_HEAD = """<?xml version="1.0" ?>
<!-- Made by scripts/make_world.py from dimos_swarm/gazebo_world.py. Edit the buildings there, not here. -->
<sdf version='1.9'>
  <world name='{name}'>
    <physics type='ode'>
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6.0e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type='adiabatic'/>
    <scene>
      <grid>false</grid>
      <ambient>0.4 0.4 0.4 1</ambient>
      <background>0.7 0.8 0.9 1</background>
      <shadows>true</shadows>
    </scene>
    <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
    <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
    <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
    <plugin filename='gz-sim-contact-system' name='gz::sim::systems::Contact'/>
    <plugin filename='gz-sim-imu-system' name='gz::sim::systems::Imu'/>
    <plugin filename='gz-sim-air-pressure-system' name='gz::sim::systems::AirPressure'/>
    <plugin filename='gz-sim-apply-link-wrench-system' name='gz::sim::systems::ApplyLinkWrench'/>
    <plugin filename='gz-sim-navsat-system' name='gz::sim::systems::NavSat'/>
    <plugin filename='gz-sim-magnetometer-system' name='gz::sim::systems::Magnetometer'/>
    <plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'>
      <render_engine>ogre2</render_engine>
    </plugin>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat:.7f}</latitude_deg>
      <longitude_deg>{lon:.7f}</longitude_deg>
      <elevation>{elevation:.2f}</elevation>
    </spherical_coordinates>
    <light name='sun' type='directional'>
      <pose>0 0 100 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>-0.5 0.1 -0.9</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
    </light>
    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry></collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <material><ambient>0.45 0.55 0.4 1</ambient><diffuse>0.45 0.55 0.4 1</diffuse></material>
        </visual>
      </link>
    </model>
"""
