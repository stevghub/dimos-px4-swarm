"""OrbitModule: the agent's skills for circling a point, such as a building.

The behaviour itself is in `dimos_swarm/behaviors/orbit.py`. The centre can be
given in metres from the takeoff point (`swarm_orbit`) or as a GPS coordinate
(`swarm_orbit_gps`). To circle a named place or an address, see
`PlacesModule.swarm_orbit_place`.
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from .. import geo
from .base import SwarmSkillModule


class OrbitModule(SwarmSkillModule):
    """Skills: swarm_orbit, swarm_orbit_gps."""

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
            laps: how many times to go round before stopping; 0 means keep circling until told otherwise
            speed: speed along the circle in m/s
            clockwise: True for clockwise seen from above, False for counter-clockwise
        """
        answer = self._fleet.fleet_orbit(
            float(north), float(east), float(radius), float(laps), float(speed), bool(clockwise)
        )
        return self._report(answer + " Call swarm_status to follow progress.", wait=False)

    @skill
    def swarm_orbit_gps(
        self,
        latitude: float = 0.0,
        longitude: float = 0.0,
        radius: float = 25.0,
        laps: float = 1.0,
        speed: float = 2.5,
        clockwise: bool = True,
    ) -> str:
        """Circle a GPS coordinate, such as a building's location. The same as swarm_orbit,
        but the centre is given as latitude and longitude.

        Args:
            latitude: centre of the circle, degrees, positive north
            longitude: centre of the circle, degrees, positive east
            radius: radius of the circle in metres (at least 5); choose one larger than the building
            laps: how many times to go round before stopping; 0 means keep circling until told otherwise
            speed: speed along the circle in m/s
            clockwise: True for clockwise seen from above, False for counter-clockwise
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
        answer = self._fleet.fleet_orbit(north, east, float(radius), float(laps), float(speed), bool(clockwise))
        return self._report(answer + " Call swarm_status to follow progress.", wait=False)
