"""How the swarm is drawn in Rerun, DimOS's viewer.

DimOS draws a robot by listening to its streams: the `RerunBridgeModule` hears
every message, and anything it knows how to draw appears in the viewer. So the
fleet module publishes three small streams of a standard DimOS message type,
`PoseArray` (a list of positions with a direction each):

    drone_poses     where every drone really is     frame "world"
    drone_targets   where every drone is told to be frame "world"
    drone_gps       every drone's GPS coordinate    frame "wgs84"

and this file tells the bridge how to draw each one, through the bridge's
`visual_override` setting. Left alone, the bridge would draw a `PoseArray` as
plain red arrows; here each drone gets its own colour, a label, a line down to
the ground (so the altitude layers are visible), a trail, a line on an altitude
chart, and a dot on a map.

Axes. Rerun and ROS use x = east, y = north, z = up. The rest of this project
says "north, east", so the conversion happens once, in the fleet module, and
everything in this file is already x-east, y-north, z-up, in metres from where
drone 1 took off. In the "wgs84" frame x is longitude, y is latitude (degrees)
and z is metres above sea level.

These functions run inside the bridge's process, not the fleet's. The trails
are remembered here because a trail is a drawing concern, not flight state.
"""
from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Sequence
from typing import Any

# One colour per drone, repeated if there are more drones than colours.
COLORS = [
    (255, 99, 71),    # drone 1: tomato
    (60, 179, 113),   # drone 2: green
    (65, 135, 245),   # drone 3: blue
    (238, 201, 0),    # drone 4: yellow
    (186, 85, 211),   # drone 5: purple
    (0, 206, 209),    # drone 6: turquoise
    (255, 140, 0),    # drone 7: orange
    (220, 220, 220),  # drone 8: light grey
]

# The fixed, downward-looking camera of PX4's `x500_mono_cam_down` Gazebo model (mono_cam: 1280 x 960,
# 1.74 rad = 100 degrees across). The picture's top edge is the way the drone's nose points.
CAMERA_FOV_H_RAD = 1.74
CAMERA_ASPECT = 960.0 / 1280.0   # picture height over width
TOP_DOWN_HEIGHT_M = 120.0  # how high above the swarm the top-down camera starts
TRACK = "world/swarm/track"  # a transform per drone (and one for the group's centre) for the camera to follow


def follow_entity() -> str | None:
    """Which entity the 3D cameras follow, from DIMOS_SWARM_FOLLOW: 1, 2, 3 ... (that drone), swarm, or none.

    The default is drone 1, the leader, so the view stays on the swarm without a double-click.
    """
    import os

    choice = os.environ.get("DIMOS_SWARM_FOLLOW", "1").strip().lower()
    if choice in ("none", "off", "0", "no"):
        return None
    if choice in ("swarm", "all", "group", "centre", "center"):
        return f"{TRACK}/swarm"
    return f"{TRACK}/drone_{int(choice)}" if choice.isdigit() else f"{TRACK}/drone_1"
TRAIL_POINTS = 400        # how much history each trail keeps
TRAIL_STEP_M = 0.5        # a point is added once a drone has moved this far
TRAIL_RESET_M = 30.0      # a jump this big means the simulator restarted: start the trail again
TRAIL_SEND_EVERY_S = 1.0  # a whole trail is re-sent each time, so do it once a second, not five times

_trails: list[deque[tuple[float, float, float]]] = []
_map_trails: list[deque[tuple[float, float]]] = []
_trail_sent = {"world": 0.0, "map": 0.0}   # when each kind of trail was last sent
_trail_dirty = {"world": False, "map": False}
_styled = {"count": 0}   # how many drones have had their chart line named and coloured


def color(index: int) -> tuple[int, int, int]:
    return COLORS[index % len(COLORS)]


def reset() -> None:
    """Forget the trails (used by tests, and when the number of drones changes)."""
    _trails.clear()
    _map_trails.clear()
    _trail_sent.update(world=0.0, map=0.0)
    _trail_dirty.update(world=False, map=False)
    _styled["count"] = 0


def _once(path: str, archetype: Any) -> Any:
    """An entry the bridge logs as "static": said once, true for the whole recording."""
    try:
        from dimos.visualization.rerun.bridge import RerunEntry
    except ImportError:   # drawing code used without DimOS, as the tests do
        return (path, archetype)
    return RerunEntry(path, archetype, True)


def _time_to_send(kind: str, changed: bool) -> bool:
    """True when this kind of trail has changed and has not been sent in the last second."""
    _trail_dirty[kind] = _trail_dirty[kind] or changed
    now = time.monotonic()
    if _trail_dirty[kind] and now - _trail_sent[kind] >= TRAIL_SEND_EVERY_S:
        _trail_sent[kind] = now
        _trail_dirty[kind] = False
        return True
    return False


def _heading_vector(pose: Any, length: float) -> list[float]:
    """The direction a pose faces, as an arrow in the ground plane."""
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return [length * math.cos(yaw), length * math.sin(yaw), 0.0]


def _extend(trails: list[deque[Any]], points: Sequence[Sequence[float]], step: float, jump: float) -> bool:
    """Add each drone's newest point to its trail, if it has moved far enough to be worth a point.

    Returns True when any trail changed, so a hovering swarm does not keep
    re-sending trails that have not moved.
    """
    changed = False
    if len(trails) != len(points):
        trails.clear()
        trails.extend(deque(maxlen=TRAIL_POINTS) for _ in points)
    for trail, point in zip(trails, points):
        if trail:
            moved = math.dist(trail[-1], point)
            if moved > jump:
                trail.clear()
            elif moved < step:
                continue
        trail.append(point)
        changed = True
    return changed


def render_drones(msg: Any) -> list[tuple[str, Any]]:
    """`drone_poses`: a labelled dot, a nose arrow, a line to the ground and a trail for every drone."""
    import rerun as rr

    poses = list(msg.poses)
    if not poses:
        return []
    positions = [(float(p.x), float(p.y), float(p.z)) for p in poses]
    colors = [color(i) for i in range(len(poses))]
    trails_changed = _extend(_trails, positions, TRAIL_STEP_M, TRAIL_RESET_M)
    out: list[tuple[str, Any]] = [
        (
            "world/swarm/drones",
            rr.Points3D(
                positions,
                colors=colors,
                radii=0.5,
                labels=[f"drone {i + 1} · {z:.0f} m" for i, (_, _, z) in enumerate(positions)],
            ),
        ),
        (
            "world/swarm/heading",
            rr.Arrows3D(origins=positions, vectors=[_heading_vector(p, 1.5) for p in poses], colors=colors),
        ),
        (
            # A thin line from each drone straight down: without it, three drones at
            # 10, 13 and 16 m look like they are on one level from most camera angles.
            "world/swarm/height",
            rr.LineStrips3D([[(x, y, 0.0), (x, y, z)] for x, y, z in positions], colors=[(120, 120, 120)], radii=0.03),
        ),
    ]
    # What each drone's fixed, downward-looking camera covers: a rectangle on the ground and four
    # lines up to the drone. Geometry only; there is no picture in the simulator (SIH) it flies in.
    footprints = [camera_footprint(x, y, z, _yaw(p)) for (x, y, z), p in zip(positions, poses)]
    out.append(
        (
            "world/swarm/camera_footprint",
            rr.LineStrips3D(
                [corners + [corners[0]] for corners in footprints]
                + [[pos, corner] for pos, corners in zip(positions, footprints) for corner in corners],
                colors=[color(i) for i in range(len(poses))] + [color(i) for i in range(len(poses)) for _ in range(4)],
                radii=0.04,
            ),
        )
    )
    # What the cameras follow: a transform at each drone (and at the middle of the group) with a point that
    # cannot be seen, so the 3D views can track it as it moves (see `follow_entity`).
    centre = (sum(p[0] for p in positions) / len(positions), sum(p[1] for p in positions) / len(positions),
              sum(p[2] for p in positions) / len(positions))
    for name, (x, y, z) in [(f"drone_{i + 1}", p) for i, p in enumerate(positions)] + [("swarm", centre)]:
        out.append((f"{TRACK}/{name}", rr.Transform3D(translation=[x, y, z])))
        out.append((f"{TRACK}/{name}", rr.Points3D([[0.0, 0.0, 0.0]], radii=0.01, colors=[(0, 0, 0, 0)])))
    # One line per drone on the altitude chart. This is where "a different altitude for
    # every drone" is easiest to see.
    if _styled["count"] != len(positions):
        # Name each chart line and give it its drone's colour. Said once, not every frame.
        _styled["count"] = len(positions)
        for i in range(len(positions)):
            style = rr.SeriesLines(colors=list(color(i)), names=f"drone {i + 1}", widths=2.0)
            out.append(_once(f"plots/altitude/drone_{i + 1}", style))
    for i, (_, _, z) in enumerate(positions):
        out.append((f"plots/altitude/drone_{i + 1}", rr.Scalars(z)))
    strips = [list(t) for t in _trails if len(t) >= 2]
    if _time_to_send("world", trails_changed) and strips:
        strip_colors = [color(i) for i, t in enumerate(_trails) if len(t) >= 2]
        out.append(("world/swarm/trails", rr.LineStrips3D(strips, colors=strip_colors, radii=0.06)))
    return out


def camera_footprint(x: float, y: float, z: float, yaw: float) -> list[tuple[float, float, float]]:
    """The four corners, on flat ground, of what a camera looking straight down from (x, y, z) sees.

    `yaw` is the pose's angle in the x-east, y-north frame; the nose points that way, and so does the
    top of the picture. This is geometry from the camera's field of view and the drone's height, not
    an image: it assumes flat ground at height zero.
    """
    half_w = z * math.tan(CAMERA_FOV_H_RAD / 2.0)
    half_h = half_w * CAMERA_ASPECT
    fwd = (math.cos(yaw), math.sin(yaw))
    right = (math.sin(yaw), -math.cos(yaw))
    corners = []
    for f, r in ((1, -1), (1, 1), (-1, 1), (-1, -1)):   # front-left, front-right, back-right, back-left
        corners.append((x + fwd[0] * f * half_h + right[0] * r * half_w,
                        y + fwd[1] * f * half_h + right[1] * r * half_w, 0.0))
    return corners


def _yaw(pose: Any) -> float:
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def render_targets(msg: Any) -> list[tuple[str, Any]]:
    """`drone_targets`: a small dot where each drone is being told to be.

    When a drone's big dot sits on its small dot, it has arrived. A gap between
    them is the drone still catching up.
    """
    import rerun as rr

    poses = list(msg.poses)
    if not poses:
        return []
    positions = [(float(p.x), float(p.y), float(p.z)) for p in poses]
    return [("world/swarm/targets", rr.Points3D(positions, colors=[color(i) for i in range(len(poses))], radii=0.12))]


def render_gps(msg: Any) -> list[tuple[str, Any]]:
    """`drone_gps`: every drone as a dot on the map, with its trail."""
    import rerun as rr

    poses = list(msg.poses)
    if not poses:
        return []
    lat_lon = [(float(p.y), float(p.x)) for p in poses]   # frame wgs84: y is latitude, x is longitude
    # About 0.5 m and 300 m, in degrees: the same step and reset rule as the 3D trails.
    trails_changed = _extend(_map_trails, lat_lon, 5e-6, 3e-3)
    out: list[tuple[str, Any]] = [
        (
            "map/drones",
            rr.GeoPoints(lat_lon=lat_lon, colors=[color(i) for i in range(len(poses))], radii=rr.Radius.ui_points(7.0)),
        )
    ]
    lines = [list(t) for t in _map_trails if len(t) >= 2]
    if _time_to_send("map", trails_changed) and lines:
        line_colors = [color(i) for i, t in enumerate(_map_trails) if len(t) >= 2]
        out.append(("map/trails", rr.GeoLineStrings(lat_lon=lines, colors=line_colors, radii=rr.Radius.ui_points(2.0))))
    return out


def swarm_rerun_layout() -> Any:
    """The window layout: a 3D view on the left; a top-down view, altitude chart and event log on the right.

    The top-down view is the same 3D scene seen from straight above, with north up and east to
    the right, so a formation is drawn as its flat shape. It starts centred on the takeoff
    point; drag to pan and scroll to zoom. It needs nothing but Rerun's 3D view.

    The street map is off by default: it needs a Rerun viewer built with its `map_view`
    feature, and a viewer without it fills the panel with "Unknown view class". Set
    DIMOS_SWARM_RERUN_MAP=1 to add it back if your viewer has it.
    """
    import os

    import rerun as rr
    import rerun.blueprint as rrb

    right: list[Any] = [
        rrb.Spatial3DView(
            origin="world",
            name="Top-down (north up, east right)",
            background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
            line_grid=rrb.LineGrid3D(plane=rr.components.Plane3D.XY.with_distance(0.0)),
            eye_controls=rrb.EyeControls3D(
                kind=rrb.Eye3DKind.Orbital,
                position=[0.0, 0.0, TOP_DOWN_HEIGHT_M],
                look_target=[0.0, 0.0, 0.0],
                eye_up=[0.0, 1.0, 0.0],
                tracking_entity=follow_entity(),
            ),
        )
    ]
    shares = [4, 3, 2, 1]
    if os.environ.get("DIMOS_SWARM_RERUN_MAP") == "1":
        right.append(rrb.MapView(origin="map", name="Map", zoom=18.0, background=rrb.MapProvider.OpenStreetMap))
        shares = [4, 3, 3, 2, 1]
    right += [
        rrb.Spatial2DView(origin="world/street_view", name="Street View"),
        rrb.TimeSeriesView(origin="plots/altitude", name="Altitude (m above takeoff)"),
        rrb.TextLogView(origin="world/swarm_events", name="Events"),
    ]
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(
                origin="world",
                name="Swarm (x east, y north, z up)",
                background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
                line_grid=rrb.LineGrid3D(plane=rr.components.Plane3D.XY.with_distance(0.0)),
                eye_controls=rrb.EyeControls3D(kind=rrb.Eye3DKind.Orbital, tracking_entity=follow_entity()),
            ),
            rrb.Vertical(*right, row_shares=shares),
            column_shares=[3, 2],
        ),
        rrb.TimePanel(state="collapsed"),
        rrb.SelectionPanel(state="hidden"),
    )


# Handed to DimOS's `vis_module` in blueprint.py. The keys are entity paths: the
# bridge names each stream "world/<stream name>".
swarm_rerun_config: dict[str, Any] = {
    "blueprint": swarm_rerun_layout,
    # A live view needs only a short history, and a viewer that connects late is sent
    # the whole buffer before it goes live.
    "memory_limit": "256MB",
    "visual_override": {
        "world/drone_poses": render_drones,
        "world/drone_targets": render_targets,
        "world/drone_gps": render_gps,
    },
}
