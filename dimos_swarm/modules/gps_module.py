"""GpsNavigationModule: the agent's skills for real-world coordinates.

Everything the swarm does is already navigated by GPS: each drone's latitude
and longitude is what the shared north/east frame is built from. This module
is where coordinates cross the boundary to the person: it reports them
(`swarm_gps`) and accepts them as a destination (`swarm_goto_gps`).

The conversion between a coordinate and the swarm's metres is done here, from
the origin carried on the `swarm_state` stream, so no RPC is needed for it.
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from .. import geo
from ..spec import refused
from .base import SwarmSkillModule


class GpsNavigationModule(SwarmSkillModule):
    """Skills: swarm_gps, swarm_goto_gps."""

    @skill
    def swarm_gps(self) -> str:
        """Report every drone's GPS location (latitude, longitude, height above sea level), how
        good its GPS fix is (fix type, satellites, accuracy), how far it is from its takeoff
        point, and the GPS location of the swarm's origin and centre. Use this when the user
        asks where the drones are in real-world coordinates."""
        state = self._fleet.fleet_state()   # ask directly: this answer should be as fresh as possible
        return state.gps_text if state.connected else state.text

    @skill
    def swarm_goto_gps(self, latitude: float = 0.0, longitude: float = 0.0, speed: float = 2.5) -> str:
        """Fly the group to a GPS coordinate. In a formation, the middle of the formation goes
        there. In follow-the-leader, the leader goes there and the others trail it. If the
        swarm is doing neither, it forms a vee first. Altitude layers are kept.

        Args:
            latitude: degrees, positive north (for example 47.3980)
            longitude: degrees, positive east (for example 8.5460)
            speed: travel speed in m/s (0.5 to 3)
        """
        latitude, longitude = float(latitude), float(longitude)
        if not geo.valid_lat_lon(latitude, longitude):
            return (
                f"Refused: {latitude}, {longitude} is not a usable GPS coordinate. "
                "Latitude is -90 to 90, longitude -180 to 180, in degrees."
            )
        state = self._latest()
        if state.origin is None:
            return state.text
        north, east = geo.to_north_east(latitude, longitude, *state.origin)
        answer = self._fleet.fleet_go_to(north, east, float(speed))
        if refused(answer):
            return answer       # said as it is: a "Target ..." in front would hide that nothing is moving
        return self._finish_trip(f"Target {geo.format_lat_lon(latitude, longitude)}. {answer}", state, north, east)

    def _finish_trip(self, answer: str, state, north: float, east: float) -> str:  # type: ignore[no-untyped-def]
        """Wait for a short trip to finish; for a long one, answer straight away with how to follow it."""
        centre = geo.to_north_east(*state.center, *state.origin) if state.center else (0.0, 0.0)
        far = geo.distance(*centre, north, east) > 50.0
        if far:
            return self._report(answer + " Call swarm_status or swarm_gps to follow progress.", wait=False)
        return self._report(answer)
