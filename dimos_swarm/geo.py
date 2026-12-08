"""Shared-frame geometry for the swarm.

Every drone reports latitude/longitude, which is one frame all drones share.
For formation maths we want metres, so the swarm picks one origin (drone 1's
start point) and works in "north, east" metres from it. These helpers convert
between the two. Over a few hundred metres the earth is flat enough that a
simple scale factor per degree is accurate to centimetres.

Conventions used across this package:
  north, east   metres from the swarm origin
  alt           metres above each drone's own takeoff point (positive = up)
  heading/yaw   compass degrees: 0 = north, 90 = east, clockwise
"""
from __future__ import annotations

import math

EARTH_RADIUS_M = 6378137.0


def to_north_east(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Latitude/longitude (degrees) -> metres north and east of the origin."""
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    east = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    return north, east


def to_lat_lon(north: float, east: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Metres north and east of the origin -> latitude/longitude (degrees)."""
    lat = lat0 + math.degrees(north / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


def rotate_to_north_east(forward: float, right: float, heading_deg: float) -> tuple[float, float]:
    """A (forward, right) offset for something facing `heading_deg` -> (north, east)."""
    h = math.radians(heading_deg)
    north = forward * math.cos(h) - right * math.sin(h)
    east = forward * math.sin(h) + right * math.cos(h)
    return north, east


def bearing_deg(from_north: float, from_east: float, to_north: float, to_east: float) -> float:
    """Compass bearing from one point to another, 0..360."""
    return math.degrees(math.atan2(to_east - from_east, to_north - from_north)) % 360.0


def wrap_180(angle_deg: float) -> float:
    """Wrap an angle to -180..180, for shortest-turn differences."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def distance(n1: float, e1: float, n2: float, e2: float) -> float:
    return math.hypot(n2 - n1, e2 - e1)


def valid_lat_lon(lat: float, lon: float) -> bool:
    """Is this a real place on earth? (0, 0) is rejected too: it is what a GPS with no fix reports."""
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return False
    return not (abs(lat) < 1e-9 and abs(lon) < 1e-9)


def format_lat_lon(lat: float, lon: float) -> str:
    """Seven decimal places is about one centimetre, which is all a drone's GPS message carries."""
    return f"{lat:.7f}, {lon:.7f}"
