"""FormationModule: the agent's skills for flying in formation.

The geometry lives in `dimos_swarm/behaviors/formation.py`. This module is the
DimOS face of it: it checks what the agent asked for, asks the fleet module to
fly it, waits on the `swarm_state` stream until the drones are in place, and
answers with where they really are.
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from ..behaviors import SHAPES
from .base import SwarmSkillModule
from .fleet_module import MAX_SPACING_M, MIN_SPACING_M


class FormationModule(SwarmSkillModule):
    """Skills: swarm_formation, swarm_turn."""

    @skill
    def swarm_formation(
        self,
        shape: str = "vee",
        spacing: float = 6.0,
        heading: float = 0.0,
        plane: str = "",
        altitude: float = 0.0,
    ) -> str:
        """Put the drones into a formation around where the group is now. The formation
        then moves with swarm_move and turns with swarm_turn.

        Shapes: line (side by side), column (nose to tail), vee (drone 1 at the point),
        echelon (diagonal), ring (evenly round a circle; three drones make a triangle),
        x (drone 1 in the centre, others on diagonal arms; a full X needs five drones).

        `plane` is required. If the user asks for the shape STANDING UP in the air, like a wall or
        a triangle with one drone on top ("vertical triangle", "upright"), use plane="upright" and
        do not ask: every drone is in one vertical plane facing `heading`, drone 1 at the top of a
        triangle (ring with three drones is an equilateral triangle). Otherwise the user must choose:
        ask them "horizontal or vertical?" if they have not said. "vertical" keeps every drone at its
        own height, so the shape is seen from the side as a staircase. "horizontal" puts all drones at
        one height, so the shape is flat when seen from above; they arrive at separate heights first
        and come to one height once everyone is in place.

        Args:
            shape: one of line, column, vee, echelon, ring, x
            spacing: metres between neighbouring drones (3 to 50; a horizontal formation needs 4 or more)
            heading: compass direction the formation faces, in degrees (0 north, 90 east)
            plane: "upright" (standing in one vertical plane), "vertical" (each drone at its own height) or "horizontal" (all at one height). Ask the user unless they said "upright" or "standing up".
            altitude: horizontal: the one height in metres; upright: the height of the lowest drones; 0 keeps the group's average height (upright: the lowest drone's current height)
        """
        shape = str(shape).strip().lower()
        if shape not in SHAPES:
            return f"Refused: unknown shape '{shape}'. Choose from: {', '.join(SHAPES)}."
        if not MIN_SPACING_M <= spacing <= MAX_SPACING_M:
            return f"Refused: spacing must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        return self._report(
            self._fleet.fleet_formation(shape, float(spacing), float(heading), str(plane), float(altitude))
        )

    @skill
    def swarm_turn(self, heading: float = 0.0) -> str:
        """Turn the formation to face a compass direction. The drones swing round the centre
        and all noses point the new way. Only works in a formation.

        Args:
            heading: compass direction in degrees (0 north, 90 east, 180 south, 270 west)
        """
        return self._report(self._fleet.fleet_turn(float(heading)))
