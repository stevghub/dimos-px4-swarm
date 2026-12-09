"""Map knowledge: turn "an address or a place name" into a GPS coordinate.

Three sources are tried, in this order:

  1. the place book   names you defined yourself ("the office", "pad A"), in a JSON file.
                      Works offline and always wins, so your own names are never
                      overridden by a business on the other side of town.
  2. Google Maps      Places API (New) text search. Best for businesses, landmarks and
                      street addresses. Needs GOOGLE_MAPS_API_KEY.
  3. OpenStreetMap    the Nominatim search service. No key needed.

Text that already is a coordinate ("47.3980, 8.5460") is recognised and used as is.

Searches are biased toward where the swarm is, so "the library" means the one
nearby. Each result also carries the size of the thing found when the map
knows it, which is what lets "circle the library" pick a radius that clears
the walls.

This file has no DimOS in it and uses only the standard library.
"""
from __future__ import annotations

import json
import math
import os
import re
import threading
import time
import urllib.parse
import urllib.request
from dataclasses import dataclass

from . import geo

USER_AGENT = "dimos-px4-swarm/0.1 (+https://github.com/stevghub/dimos-px4-swarm)"
GOOGLE_URL = "https://places.googleapis.com/v1/places:searchText"
OSM_URL = "https://nominatim.openstreetmap.org/search"
DEFAULT_PLACE_BOOK = "~/.config/dimos-px4-swarm/places.json"
_TIMEOUT_S = 10
OSM_MIN_INTERVAL_S = 1.0   # OpenStreetMap's usage policy: at most one request a second

_osm_lock = threading.Lock()
_osm_last_request = 0.0


def _osm_fetch(request: urllib.request.Request, fetch=None) -> bytes:  # type: ignore[no-untyped-def]
    """Send one request to OpenStreetMap, never sooner than a second after the one before.

    Every OpenStreetMap request in this file goes through here, so a lookup that needs
    two of them (the search, then the building at that point) is spaced out as well.
    A stand-in `fetch` (tests) is not the real service and is not slowed down.
    """
    global _osm_last_request
    if fetch is not None:
        return fetch(request)
    with _osm_lock:
        wait = OSM_MIN_INTERVAL_S - (time.monotonic() - _osm_last_request)
        if wait > 0:
            time.sleep(wait)
        try:
            return _fetch(request)
        finally:
            _osm_last_request = time.monotonic()

# A "place" wider than this is a district or a city, not something to circle.
_MAX_BUILDING_SIZE_M = 400.0
_ORBIT_MARGIN_M = 12.0     # how far outside the walls the circle is drawn
_MIN_ORBIT_RADIUS_M = 15.0


@dataclass
class Place:
    name: str                    # what the map calls it
    lat: float
    lon: float
    source: str                  # "place book", "Google Maps", "OpenStreetMap" or "coordinates"
    address: str = ""
    size_m: float | None = None  # the longest side of its outline in metres, when the map knows it
    reach_m: float | None = None      # how far its outline reaches from its centre, when the map has the outline
    height_m: float | None = None     # roof height in metres, when the map knows it
    height_source: str = ""           # where that height came from, for the answer

    def suggested_orbit_radius(self) -> float | None:
        """A radius that circles the place clear of its walls, or None if its size is unknown or too big."""
        if self.reach_m is not None and self.reach_m * 2.0 <= _MAX_BUILDING_SIZE_M:
            return max(_MIN_ORBIT_RADIUS_M, math.ceil(self.reach_m + _ORBIT_MARGIN_M))
        if self.size_m is None or self.size_m > _MAX_BUILDING_SIZE_M:
            return None
        return max(_MIN_ORBIT_RADIUS_M, math.ceil(self.size_m / 2.0 + _ORBIT_MARGIN_M))

    def describe(self) -> str:
        text = f"{self.name} ({self.source}) at {geo.format_lat_lon(self.lat, self.lon)}"
        if self.address and self.address != self.name:
            text += f", {self.address}"
        if self.size_m is not None and self.size_m <= _MAX_BUILDING_SIZE_M:
            text += f", about {self.size_m:.0f} m across"
        if self.height_m is not None:
            text += f", roof about {self.height_m:.0f} m high ({self.height_source})"
        return text


class PlaceLookupError(Exception):
    """Nothing was found, with the reason from each source that was tried."""


def parse_coordinates(text: str) -> Place | None:
    """ "47.3980, 8.5460" -> a Place. Anything else -> None.

    Two bare whole numbers with only a space between them ("12 34") are not taken for a
    coordinate: that is far more likely a house number or part of a name. A comma, or a
    decimal point in either number, is what marks a coordinate.
    """
    match = re.match(r"^\s*(-?\d{1,2}(?:\.\d+)?)\s*([, ])\s*(-?\d{1,3}(?:\.\d+)?)\s*$", text)
    if not match:
        return None
    if "," not in text and "." not in text:
        return None
    lat, lon = float(match.group(1)), float(match.group(3))
    if not geo.valid_lat_lon(lat, lon):
        return None
    return Place(geo.format_lat_lon(lat, lon), lat, lon, "coordinates")


def _box_size_m(south: float, north: float, west: float, east: float) -> float:
    """The longest side, in metres, of a box given by its corner latitudes and longitudes."""
    height = geo.distance(*geo.to_north_east(north, west, south, west), 0.0, 0.0)
    width = geo.distance(*geo.to_north_east(south, east, south, west), 0.0, 0.0)
    return max(height, width)


# ---- 1. the place book ----------------------------------------------------------------------


def load_place_book(path: str | None = None) -> dict[str, dict]:
    """Read the user's own named places. A missing file is simply an empty book.

    The file is JSON, one entry per name:
        {"the office": {"lat": 37.78097, "lon": -122.40688, "size_m": 30},
         "pad a":      {"lat": 37.78020, "lon": -122.40771}}
    """
    path = os.path.expanduser(path or os.environ.get("DIMOS_SWARM_PLACES_FILE") or DEFAULT_PLACE_BOOK)
    if not os.path.isfile(path):
        return {}
    with open(path, encoding="utf-8") as handle:
        raw = json.load(handle)
    book = {}
    for name, entry in raw.items():
        lat, lon = float(entry["lat"]), float(entry["lon"])
        if not geo.valid_lat_lon(lat, lon):
            raise ValueError(f"Place book entry '{name}' has an unusable coordinate: {lat}, {lon}")
        book[name.strip().lower()] = {"name": name.strip(), **entry, "lat": lat, "lon": lon}
    return book


def _normalise(text: str) -> str:
    """Lower-case, and drop a leading "the" so "the office" and "office" are the same name."""
    text = re.sub(r"\s+", " ", text.strip().lower())
    return re.sub(r"^the ", "", text)


def from_place_book(query: str, book: dict[str, dict]) -> Place | None:
    wanted = _normalise(query)
    for key, entry in book.items():
        if _normalise(key) == wanted:
            size = entry.get("size_m")
            return Place(
                entry["name"], entry["lat"], entry["lon"], "place book",
                address=str(entry.get("address", "")), size_m=float(size) if size is not None else None,
            )
    return None


# ---- 2. Google Maps ----------------------------------------------------------------------------


def from_google(query: str, api_key: str, near: tuple[float, float] | None = None, fetch=None) -> Place | None:
    """Google Places API (New), text search. The key travels in a header, never in the URL."""
    body: dict = {"textQuery": query, "pageSize": 1}
    if near is not None:
        body["locationBias"] = {
            "circle": {"center": {"latitude": near[0], "longitude": near[1]}, "radius": 20000.0}
        }
    request = urllib.request.Request(
        GOOGLE_URL,
        data=json.dumps(body).encode(),
        headers={
            "Content-Type": "application/json",
            "X-Goog-Api-Key": api_key,
            "X-Goog-FieldMask": "places.displayName,places.formattedAddress,places.location,places.viewport",
        },
    )
    places = json.loads((fetch or _fetch)(request)).get("places", [])
    if not places:
        return None
    first = places[0]
    size = None
    viewport = first.get("viewport")
    if viewport:
        size = _box_size_m(
            viewport["low"]["latitude"], viewport["high"]["latitude"],
            viewport["low"]["longitude"], viewport["high"]["longitude"],
        )
    return Place(
        first.get("displayName", {}).get("text", query),
        float(first["location"]["latitude"]),
        float(first["location"]["longitude"]),
        "Google Maps",
        address=first.get("formattedAddress", ""),
        size_m=size,
    )


# ---- 3. OpenStreetMap ---------------------------------------------------------------------------


def from_osm(query: str, near: tuple[float, float] | None = None, fetch=None) -> Place | None:
    """OpenStreetMap's Nominatim search. Free, no key; please keep it to about one request a second."""
    params = {"q": query, "format": "jsonv2", "limit": "1"}
    if near is not None:
        # Prefer results inside a box of roughly 50 km round the swarm, without excluding others.
        d_lat = 0.25
        d_lon = 0.25 / max(math.cos(math.radians(near[0])), 0.1)
        params["viewbox"] = f"{near[1] - d_lon},{near[0] + d_lat},{near[1] + d_lon},{near[0] - d_lat}"
    request = urllib.request.Request(
        OSM_URL + "?" + urllib.parse.urlencode(params), headers={"User-Agent": USER_AGENT}
    )
    results = json.loads(_osm_fetch(request, fetch))
    if not results:
        return None
    first = results[0]
    display = str(first.get("display_name", ""))
    size = None
    box = first.get("boundingbox")   # [south, north, west, east], as strings
    if box and len(box) == 4:
        size = _box_size_m(float(box[0]), float(box[1]), float(box[2]), float(box[3]))
    return Place(
        first.get("name") or display.split(",")[0] or query,
        float(first["lat"]),
        float(first["lon"]),
        "OpenStreetMap",
        address=display,
        size_m=size,
    )


OSM_REVERSE_URL = "https://nominatim.openstreetmap.org/reverse"
_FLOOR_HEIGHT_M = 3.2          # a floor, for turning "building:levels" into a height
_NOT_A_BUILDING = {"highway", "boundary", "landuse", "natural", "waterway", "railway", "place"}


def _parse_height(text: str) -> float | None:
    """OpenStreetMap writes heights as "45", "45 m", "12.5" or "150 ft". Anything else is ignored."""
    match = re.match(r"^\s*(\d+(?:[.,]\d+)?)\s*(m|ft|feet|')?\s*$", str(text))
    if not match:
        return None
    value = float(match.group(1).replace(",", "."))
    if match.group(2) in ("ft", "feet", "'"):
        value *= 0.3048
    return value if 0.0 < value < 1000.0 else None


def _outline_reach_m(geometry: dict, lat: float, lon: float) -> float | None:
    """How far a building's outline reaches from (lat, lon), in metres."""
    rings: list = []
    if geometry.get("type") == "Polygon":
        rings = geometry.get("coordinates", [])[:1]
    elif geometry.get("type") == "MultiPolygon":
        rings = [poly[0] for poly in geometry.get("coordinates", []) if poly]
    reach = None
    for ring in rings:
        for point in ring:
            north, east = geo.to_north_east(float(point[1]), float(point[0]), lat, lon)
            far = math.hypot(north, east)
            reach = far if reach is None else max(reach, far)
    return reach


def building_at(lat: float, lon: float, fetch=None) -> dict | None:
    """What OpenStreetMap knows about the building at a point: its outline reach and roof height.

    Uses Nominatim's reverse lookup at building zoom. Returns None when the point is
    not inside a mapped building. Both numbers are optional: many buildings are mapped
    without a height, and a height missing here means "unknown", never "zero".
    """
    params = {
        "lat": f"{lat:.7f}", "lon": f"{lon:.7f}", "format": "jsonv2", "zoom": "18",
        "extratags": "1", "polygon_geojson": "1",
    }
    request = urllib.request.Request(
        OSM_REVERSE_URL + "?" + urllib.parse.urlencode(params), headers={"User-Agent": USER_AGENT}
    )
    result = json.loads(_osm_fetch(request, fetch))
    if not isinstance(result, dict) or "error" in result or result.get("category") in _NOT_A_BUILDING:
        return None
    extra = result.get("extratags") or {}
    reach = _outline_reach_m(result.get("geojson") or {}, lat, lon)
    height, source = None, ""
    if "height" in extra and _parse_height(extra["height"]) is not None:
        height, source = _parse_height(extra["height"]), "OpenStreetMap height tag"
    elif "building:levels" in extra and _parse_height(extra["building:levels"]) is not None:
        levels = _parse_height(extra["building:levels"])
        height, source = levels * _FLOOR_HEIGHT_M, f"estimated from {levels:g} floors"
    if reach is None and height is None:
        return None
    return {"reach_m": reach, "height_m": height, "height_source": source}


def add_building_info(place: Place, fetch=None) -> Place:
    """Fill in the outline and roof height of a place from OpenStreetMap. A failure leaves it as it was."""
    try:
        info = building_at(place.lat, place.lon, fetch)
    except Exception:
        return place
    if info:
        if place.reach_m is None:
            place.reach_m = info["reach_m"]
        if place.height_m is None:
            place.height_m, place.height_source = info["height_m"], info["height_source"]
    return place


def _fetch(request: urllib.request.Request) -> bytes:
    with urllib.request.urlopen(request, timeout=_TIMEOUT_S) as response:
        return response.read()


# ---- all three together ---------------------------------------------------------------------------


def _find_place(
    query: str,
    near: tuple[float, float] | None = None,
    book: dict[str, dict] | None = None,
    google_key: str | None = None,
    fetch=None,
) -> Place:
    """Look a place up: coordinates, then the place book, then Google Maps, then OpenStreetMap.

    Raises PlaceLookupError, saying what each source answered, if none of them finds it.
    `fetch` exists so tests can stand in for the network.
    """
    query = query.strip()
    if not query:
        raise PlaceLookupError("No place was given.")
    found = parse_coordinates(query)
    if found:
        return found
    found = from_place_book(query, book if book is not None else load_place_book())
    if found:
        return found

    tried = []
    key = (google_key if google_key is not None else os.environ.get("GOOGLE_MAPS_API_KEY", "")).strip()
    if key:
        try:
            found = from_google(query, key, near, fetch)
            if found:
                return found
            tried.append("Google Maps found nothing")
        except Exception as exc:  # fall through to OpenStreetMap
            tried.append(f"Google Maps failed ({type(exc).__name__}: {exc})")
    else:
        tried.append("Google Maps not used (no GOOGLE_MAPS_API_KEY)")
    try:
        found = from_osm(query, near, fetch)
        if found:
            return found
        tried.append("OpenStreetMap found nothing")
    except Exception as exc:
        tried.append(f"OpenStreetMap failed ({type(exc).__name__}: {exc})")
    raise PlaceLookupError(f"Could not find '{query}': " + "; ".join(tried) + ".")


def find_place(
    query: str,
    near: tuple[float, float] | None = None,
    book: dict[str, dict] | None = None,
    google_key: str | None = None,
    fetch=None,
    building: bool = False,
) -> Place:
    """Look a place up (see `_find_place`); with `building=True`, also fetch its outline and roof height."""
    found = _find_place(query, near, book, google_key, fetch)
    if building:
        add_building_info(found, fetch)
    return found
