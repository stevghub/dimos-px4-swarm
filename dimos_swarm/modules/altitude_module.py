"""AltitudeLayersModule: the agent's skills for giving each drone its own height.

Altitude layers apply to whatever the swarm is doing, and they are its main
collision protection (see `dimos_swarm/altitude_layers.py`). This module reads
the current layers from the `swarm_state` stream, so changing one drone's
height leaves the others exactly where they are.
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from .. import altitude_layers
from .base import SwarmSkillModule


class AltitudeLayersModule(SwarmSkillModule):
    """Skills: swarm_set_altitudes, swarm_set_drone_altitude."""

    @skill
    def swarm_set_altitudes(self, altitude: float = 10.0, step: float = 3.0) -> str:
        """Give every drone its own height: drone 1 at `altitude`, each next drone `step`
        metres higher. Use a negative step to stack them downward instead, or a step of 0 to put
        all drones at one height. This applies on top of whatever the swarm is doing and does
        not interrupt it: an orbit keeps turning while the heights change. Drones may only
        share a height in a formation that has arrived, an orbit, or a hover; otherwise this
        refuses and says why.

        Args:
            altitude: height of drone 1 in metres (2 to 120)
            step: height difference from one drone to the next, in metres
        """
        state = self._latest()
        if not state.connected:
            return state.text
        layers = altitude_layers.stacked(float(altitude), float(step), state.count)
        return self._report(self._fleet.fleet_set_altitudes(layers), wait=False)

    @skill
    def swarm_set_drone_altitude(self, drone: int = 1, altitude: float = 10.0) -> str:
        """Change the height of one drone and leave the others where they are.

        Args:
            drone: which drone (1, 2 or 3)
            altitude: its new height in metres (2 to 120)
        """
        state = self._latest()
        if not state.connected:
            return state.text
        if not 1 <= int(drone) <= state.count:
            return f"Refused: drone must be between 1 and {state.count}."
        layers = list(state.altitudes)        # the other drones keep the layers they have now
        layers[int(drone) - 1] = float(altitude)
        return self._report(self._fleet.fleet_set_altitudes(layers), wait=False)
