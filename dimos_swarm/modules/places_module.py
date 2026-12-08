"""PlacesModule: map knowledge. Go to, or circle, a place by its name or address.

"Circle 454 Natoma Street" is two jobs: find out where that is, then fly there.
The first job is `dimos_swarm/places.py`, which looks the text up in your own
place book, then Google Maps (if GOOGLE_MAPS_API_KEY is set), then
OpenStreetMap. The second job is handed to the fleet module, exactly as the GPS
and orbit modules do.

This module has TWO inputs:

  gps_location: In[LatLon]     where the swarm is, from the fleet module. Searches are
                               biased toward it, so "the library" means the nearby one.
  swarm_state: In[SwarmState]  from the base class: the origin, for converting the
                               answer into the swarm's own metres.

A lookup sends the place text, and the swarm's approximate position, to Google
or OpenStreetMap. Nothing is sent for coordinates or place-book names.
"""
from __future__ import annotations

import threading
import time
from typing import Any

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.core.stream import In
from dimos.mapping.models import LatLon
from reactivex.disposable import Disposable

from .. import geo, places
from ..spec import refused
from .base import SwarmSkillModule, logger

_MIN_SECONDS_BETWEEN_LOOKUPS = 1.0   # OpenStreetMap's usage policy asks for at most one request a second


class PlacesConfig(ModuleConfig):
    places_file: str = ""            # your own named places (JSON); empty = ~/.config/dimos-px4-swarm/places.json


class PlacesModule(SwarmSkillModule):
    """Skills: swarm_find_place, swarm_goto_place, swarm_orbit_place."""

    config: PlacesConfig

    gps_location: In[LatLon]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._location: LatLon | None = None
        self._lookup_lock = threading.Lock()
        self._last_lookup = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.gps_location.subscribe(self._on_location)))

    @rpc
    def stop(self) -> None:
        super().stop()

    def _on_location(self, location: LatLon) -> None:
        if self._location is None:
            logger.info(f"PlacesModule: receiving gps_location ({location.lat:.5f}, {location.lon:.5f})")
        self._location = location

    # ---- looking a place up ------------------------------------------------------

    def _find(self, place: str) -> places.Place | str:
        """Look a place up. Returns the Place, or a sentence explaining why not."""
        near = (self._location.lat, self._location.lon) if self._location is not None else None
        try:
            book = places.load_place_book(self.config.places_file or None)
        except Exception as exc:
            return f"Refused: the place book could not be read ({exc})."
        with self._lookup_lock:
            wait = _MIN_SECONDS_BETWEEN_LOOKUPS - (time.monotonic() - self._last_lookup)
            if wait > 0:
                time.sleep(wait)
            try:
                return places.find_place(place, near=near, book=book)
            except places.PlaceLookupError as exc:
                return f"Refused: {exc}"
            finally:
                self._last_lookup = time.monotonic()

    def _describe(self, found: places.Place, state) -> tuple[str, float, float]:  # type: ignore[no-untyped-def]
        """A sentence about the place, and where it is in the swarm's own metres."""
        north, east = geo.to_north_east(found.lat, found.lon, *state.origin)
        centre = geo.to_north_east(*state.center, *state.origin) if state.center else (0.0, 0.0)
        dist = geo.distance(*centre, north, east)
        bearing = geo.bearing_deg(*centre, north, east)
        return f"Found {found.describe()}; {dist:.0f} m from the swarm, bearing {bearing:.0f}.", north, east

    # ---- skills ----------------------------------------------------------------------

    @skill
    def swarm_find_place(self, place: str = "") -> str:
        """Look up an address, a landmark, a business or one of the user's own named places,
        and report its GPS coordinate, how far it is from the swarm and in which direction,
        and how big it is when the map knows. This does not move the drones. Use it to check
        a place before flying there, or when the user asks where something is.

        Args:
            place: an address, a place name, or "latitude, longitude"
        """
        found = self._find(place)
        if isinstance(found, str):
            return found
        state = self._latest()
        if state.origin is None:
            return f"Found {found.describe()}. (The swarm is not connected, so no distance is known.)"
        sentence, north, east = self._describe(found, state)
        radius = found.suggested_orbit_radius()
        if radius is not None:
            sentence += f" A circle of {radius:.0f} m radius would clear it."
        far = geo.distance(0.0, 0.0, north, east)
        if state.max_range and far > state.max_range:
            sentence += (
                f" It is {far:.0f} m from the takeoff area, beyond the {state.max_range:.0f} m limit, "
                "so the swarm will not fly there."
            )
        return sentence

    @skill
    def swarm_goto_place(self, place: str = "", speed: float = 2.5) -> str:
        """Fly the group to an address, a landmark, a business or one of the user's own named
        places. In a formation, the middle of the formation goes there; in follow-the-leader,
        the leader goes and the others trail. Altitude layers are kept, and the drones stay at
        their flying height: this does not land them there.

        Args:
            place: an address, a place name, or "latitude, longitude"
            speed: travel speed in m/s (0.5 to 3)
        """
        state = self._latest()
        if state.origin is None:
            return state.text
        found = self._find(place)
        if isinstance(found, str):
            return found
        sentence, north, east = self._describe(found, state)
        answer = self._fleet.fleet_go_to(north, east, float(speed))
        if refused(answer):
            return f"{sentence} {answer}"
        centre = geo.to_north_east(*state.center, *state.origin) if state.center else (0.0, 0.0)
        if geo.distance(*centre, north, east) > 50.0:
            return self._report(f"{sentence} {answer} Call swarm_status or swarm_gps to follow progress.", wait=False)
        return self._report(f"{sentence} {answer}")

    @skill
    def swarm_orbit_place(
        self, place: str = "", radius: float = 0.0, laps: float = 1.0, speed: float = 2.5, clockwise: bool = True
    ) -> str:
        """Circle an address, a landmark, a building or one of the user's own named places, with
        the drones spread evenly round the circle, each at its own altitude layer and every
        nose pointed at it. Leave radius at 0 to have it chosen from the size of the place
        when the map knows it (otherwise 25 m is used). Make sure the altitude layers are
        higher than the building.

        Args:
            place: an address, a place name, or "latitude, longitude"
            radius: radius of the circle in metres; 0 = choose from the place's size
            laps: how many times to go round before stopping
            speed: speed along the circle in m/s
            clockwise: True for clockwise seen from above, False for counter-clockwise
        """
        state = self._latest()
        if state.origin is None:
            return state.text
        found = self._find(place)
        if isinstance(found, str):
            return found
        sentence, north, east = self._describe(found, state)
        chosen = float(radius)
        if chosen <= 0:
            suggested = found.suggested_orbit_radius()
            if suggested is not None:
                chosen = suggested
                sentence += f" Radius {chosen:.0f} m chosen from its size."
            else:
                chosen = 25.0
                sentence += " Its size is not known, so the default 25 m radius is used."
        answer = self._fleet.fleet_orbit(north, east, chosen, float(laps), float(speed), bool(clockwise))
        if refused(answer):
            return f"{sentence} {answer}"
        return self._report(f"{sentence} {answer} Call swarm_status to follow progress.", wait=False)
