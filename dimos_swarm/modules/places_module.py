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

It has ONE output, `street_view: Out[Image]`: a Street View photo of the address,
which the Rerun viewer draws, so a person can see which building the drones were
sent to. The agent cannot see that picture and does not need to; it is for the user.

A lookup sends the place text, and the swarm's approximate position, to Google
or OpenStreetMap. Looking up a building sends its coordinates to OpenStreetMap, and
a Street View photo sends them to Google. Nothing is sent for coordinates or
place-book names alone.
"""
from __future__ import annotations

import os
import threading
from typing import Any

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.models import LatLon
from dimos.msgs.sensor_msgs.Image import Image
from reactivex.disposable import Disposable

from .. import altitude_layers, geo, places, streetview
from ..spec import refused
from .base import SwarmSkillModule, logger

ROOF_CLEARANCE_M = 10.0   # the lowest drone flies at least this far above a known roof


class PlacesConfig(ModuleConfig):
    places_file: str = ""            # your own named places (JSON); empty = ~/.config/dimos-px4-swarm/places.json


class PlacesModule(SwarmSkillModule):
    """Skills: swarm_find_place, swarm_goto_place, swarm_orbit_place, swarm_street_view."""

    config: PlacesConfig

    gps_location: In[LatLon]
    street_view: Out[Image]   # a Street View photo of the address last looked at, for the viewer

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._location: LatLon | None = None
        self._lookup_lock = threading.Lock()   # one lookup at a time; places.py spaces out the map requests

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

    def _find(self, place: str, building: bool = False) -> places.Place | str:
        """Look a place up. Returns the Place, or a sentence explaining why not.

        With `building=True` the outline and roof height are looked up as well.
        """
        near = (self._location.lat, self._location.lon) if self._location is not None else None
        try:
            book = places.load_place_book(self.config.places_file or None)
        except Exception as exc:
            return f"Refused: the place book could not be read ({exc})."
        with self._lookup_lock:
            try:
                return places.find_place(place, near=near, book=book, building=building)
            except places.PlaceLookupError as exc:
                return f"Refused: {exc}"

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
        found = self._find(place, building=True)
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

    # ---- Street View -------------------------------------------------------------------

    def _show_street_view(self, found: places.Place) -> str:
        """Fetch a Street View photo of the place and send it to the viewer. Returns a sentence about it.

        Never raises: a missing key or missing imagery is worth a sentence, not a failed flight.
        """
        key = os.environ.get("GOOGLE_MAPS_API_KEY", "").strip()
        if not key:
            return "No Street View photo: set GOOGLE_MAPS_API_KEY (with the Street View Static API enabled)."
        try:
            view = streetview.fetch_street_view(found.lat, found.lon, key)
            self.street_view.publish(Image.from_file(view.path))
        except streetview.StreetViewError as exc:
            return f"No Street View photo: {exc}."
        except Exception as exc:
            return f"No Street View photo ({type(exc).__name__})."
        return f"{view.describe()} is shown in the viewer's Street View panel; check it is the right building."

    @skill
    def swarm_street_view(self, place: str = "") -> str:
        """Show a Google Street View photo of an address or place in the viewer, facing the
        building, so the user can see which building it is. This does not move the drones.
        You cannot see the picture; tell the user to look at the Street View panel.

        Args:
            place: an address, a place name, or "latitude, longitude"
        """
        found = self._find(place)
        if isinstance(found, str):
            return found
        return f"{found.describe()}. {self._show_street_view(found)}"

    @skill
    def swarm_orbit_place(
        self,
        place: str = "",
        radius: float = 0.0,
        laps: float = 1.0,
        speed: float = 2.5,
        clockwise: bool = True,
        height: float = 0.0,
    ) -> str:
        """Circle an address, a landmark, a building or one of the user's own named places.
        For a building it works out what to do: the radius comes from the building's outline,
        the drones first climb to at least 10 m above its roof (if the roof height is known or
        given), then they spread evenly round the circle, each at its own altitude layer with
        every nose pointed at it. A Street View photo of the address is shown in the viewer.

        If the answer says HEIGHT UNKNOWN, the map has no roof height for this building and
        the circle was NOT started: ask the user how tall it is, then call this again with `height`.

        Args:
            place: an address, a place name, or "latitude, longitude"
            radius: radius of the circle in metres; 0 = choose from the building's outline (25 m if unknown)
            laps: how many times to go round before stopping; 0 means keep circling until told otherwise
            speed: speed along the circle in m/s
            clockwise: True for clockwise seen from above, False for counter-clockwise
            height: the roof height in metres if the user gave it; 0 = look it up
        """
        state = self._latest()
        if state.origin is None:
            return state.text
        if not state.flying:
            return "Not ready: the drones are on the ground. Use swarm_takeoff first."
        found = self._find(place, building=True)
        if isinstance(found, str):
            return found
        if height > 0:
            found.height_m, found.height_source = float(height), "given by the user"
        sentence, north, east = self._describe(found, state)
        chosen = float(radius)
        if chosen <= 0:
            suggested = found.suggested_orbit_radius()
            if suggested is not None:
                chosen = suggested
                sentence += f" Radius {chosen:.0f} m chosen from its outline."
            else:
                chosen = 25.0
                sentence += " Its size is not known, so the default 25 m radius is used."

        # Fly above the roof. The climb happens BEFORE the circle starts: the drones reach the
        # circle from outside it, but the walls are only metres inside, so height is the margin.
        layers = list(state.altitudes)
        raised: list[float] | None = None
        if found.height_m is None and state.tallest is not None:
            # The user has said nothing in the area is taller than this, so the roof is not either.
            found.height_m, found.height_source = float(state.tallest), "the tallest point you gave for the area"
            sentence += f" The map has no roof height here, so the tallest point you gave ({state.tallest:g} m) is used."
        if found.height_m is None:
            # Nothing says how tall it is. Flying to the circle at the present heights could meet the
            # building, so nothing is flown until a person has said how tall it is.
            return (
                f"{sentence} HEIGHT UNKNOWN: the map has no roof height for this building, so the circle was "
                f"NOT started and the drones have not moved. The altitude layers are {min(layers):g} to "
                f"{max(layers):g} m. Ask the user how tall the building is, then call swarm_orbit_place again "
                "with height set to their answer."
            )
        needed = found.height_m + ROOF_CLEARANCE_M
        if layers and min(layers) < needed:
            raised = [a + (needed - min(layers)) for a in layers]
            if max(raised) > altitude_layers.MAX_ALTITUDE_M:
                return (
                    f"{sentence} Refused: clearing a {found.height_m:.0f} m roof needs layers up to "
                    f"{max(raised):.0f} m, above the {altitude_layers.MAX_ALTITUDE_M:g} m limit."
                )
            sentence += f" Climbing to {min(raised):g}-{max(raised):g} m first, to clear the roof; the circle starts once they are there."
        else:
            sentence += f" The layers ({min(layers):g}+ m) already clear the roof."

        sentence += " " + self._show_street_view(found)
        answer = self._fleet.fleet_orbit(north, east, chosen, float(laps), float(speed), bool(clockwise), raised)
        if refused(answer):
            return f"{sentence} {answer}"
        return self._report(f"{sentence} {answer} Call swarm_status to follow progress.", wait=False)
