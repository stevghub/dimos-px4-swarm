"""Street View: a picture of the address, so a person can check the drones are going to the right building.

Google's Street View Static API gives a photo taken from the road. It does NOT say how
tall or how wide a building is, so nothing here measures anything: the radius and the
roof height come from OpenStreetMap (see `places.building_at`). What the photo is good
for is the human check, "yes, that is the building I meant", which a coordinate cannot
give you.

Two requests are made. The metadata request says whether there is imagery near the
point, and where the camera stood and when. It is free. The image request then asks
for a view from that spot, turned to face the building. Both need GOOGLE_MAPS_API_KEY
with the "Street View Static API" switched on for the key's project, and that API is
billed per image.

Google's terms limit storing and analysing Street View imagery. So one image is kept
in a temporary file, replaced by the next, and used only to be looked at.

The key travels in the URL, because this API has no other place for it. Error messages
here therefore never contain a URL.

This file has no DimOS in it and uses only the standard library.
"""
from __future__ import annotations

import json
import math
import os
import tempfile
import urllib.parse
import urllib.request
from dataclasses import dataclass

from . import geo

USER_AGENT = "dimos-px4-swarm/0.1 (+https://github.com/stevghub/dimos-px4-swarm)"
METADATA_URL = "https://maps.googleapis.com/maps/api/streetview/metadata"
IMAGE_URL = "https://maps.googleapis.com/maps/api/streetview"
_TIMEOUT_S = 15
_SEARCH_RADIUS_M = 100        # how far from the address the nearest street imagery may be


class StreetViewError(Exception):
    """No picture, with a reason that is safe to show (it never contains the API key)."""


@dataclass
class StreetView:
    path: str            # where the JPEG was saved
    camera_lat: float    # where the camera stood
    camera_lon: float
    date: str            # when it was taken, "2023-05" style, or "" if Google did not say
    heading: float       # the way the camera faces, toward the address
    distance_m: float    # how far the camera was from the address
    copyright: str

    def describe(self) -> str:
        when = f", taken {self.date}" if self.date else ""
        return (
            f"Street View from {self.distance_m:.0f} m away, facing {self.heading:.0f}{when} "
            f"({self.copyright or 'Google'})"
        )


def _fetch(request: urllib.request.Request) -> bytes:
    with urllib.request.urlopen(request, timeout=_TIMEOUT_S) as response:
        return response.read()


def _get(url: str, params: dict, fetch) -> bytes:  # type: ignore[no-untyped-def]
    request = urllib.request.Request(url + "?" + urllib.parse.urlencode(params), headers={"User-Agent": USER_AGENT})
    try:
        return (fetch or _fetch)(request)
    except Exception as exc:   # the URL, and so the key, may be in the message: say only what kind of failure
        code = getattr(exc, "code", None)
        raise StreetViewError(f"the Street View request failed ({type(exc).__name__}{f' {code}' if code else ''})") from None


_STATUS_TEXT = {
    "ZERO_RESULTS": "Google has no Street View imagery near that address",
    "NOT_FOUND": "Google could not find that location",
    "REQUEST_DENIED": "Google refused the key (is the Street View Static API enabled for it?)",
    "OVER_QUERY_LIMIT": "the key is over its quota",
    "INVALID_REQUEST": "Google rejected the request",
    "UNKNOWN_ERROR": "Google had a server error; try again",
}


def fetch_street_view(lat: float, lon: float, api_key: str, fetch=None, out_dir: str | None = None) -> StreetView:  # type: ignore[no-untyped-def]
    """Get a Street View photo of a point, from the nearest street, turned to face it."""
    if not api_key:
        raise StreetViewError("no GOOGLE_MAPS_API_KEY is set")
    meta = json.loads(
        _get(
            METADATA_URL,
            {"location": f"{lat:.7f},{lon:.7f}", "radius": _SEARCH_RADIUS_M, "source": "outdoor", "key": api_key},
            fetch,
        )
    )
    status = meta.get("status", "UNKNOWN_ERROR")
    if status != "OK":
        raise StreetViewError(_STATUS_TEXT.get(status, f"Google answered {status}"))
    camera = meta["location"]
    cam_lat, cam_lon = float(camera["lat"]), float(camera["lng"])
    to_north, to_east = geo.to_north_east(lat, lon, cam_lat, cam_lon)   # the address, seen from the camera
    heading = geo.bearing_deg(0.0, 0.0, to_north, to_east) if math.hypot(to_north, to_east) > 0.5 else 0.0
    image = _get(
        IMAGE_URL,
        {
            "size": "640x400", "pano": meta.get("pano_id", ""), "heading": f"{heading:.0f}", "pitch": "15",
            "fov": "80", "source": "outdoor", "return_error_code": "true", "key": api_key,
        },
        fetch,
    )
    if not image.startswith(b"\xff\xd8"):   # a JPEG starts with these two bytes; anything else is an error page
        raise StreetViewError("Google did not return a picture")
    folder = out_dir or os.path.join(tempfile.gettempdir(), "dimos-px4-swarm-street-view")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, "latest.jpg")
    with open(path, "wb") as handle:
        handle.write(image)
    return StreetView(
        path, cam_lat, cam_lon, str(meta.get("date", "")), heading,
        math.hypot(to_north, to_east), str(meta.get("copyright", "")),
    )
