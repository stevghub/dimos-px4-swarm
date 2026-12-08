"""FollowLeaderModule: the agent's skills for follow-the-leader.

The behaviour itself is in `dimos_swarm/behaviors/follow_leader.py`. Once it is
running, the leader is moved with `swarm_move`, `swarm_goto_gps` or
`swarm_goto_place`, and the others fly the path it flew. Where the followers sit
relative to that path can be changed at any time with `swarm_follow_layout` (a
named arrangement) or `swarm_follow_slot` (one drone at a time).
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from ..behaviors.follow_leader import LAYOUTS
from .base import SwarmSkillModule
from .fleet_module import MAX_SPACING_M, MIN_SPACING_M


class FollowLeaderModule(SwarmSkillModule):
    """Skills: swarm_follow_leader, swarm_follow_layout, swarm_follow_slot."""

    @skill
    def swarm_follow_leader(self, leader: int = 1, gap: float = 6.0, layout: str = "column") -> str:
        """Switch to follow-the-leader: one drone leads and the others fly the same path it
        flies (through the same corners, not across them), arranged in a layout. Then use
        swarm_move (or swarm_goto_gps, or swarm_goto_place) to send the leader somewhere.

        Layouts: column (nose to tail on the path), vee (followers alternate left and right
        behind the leader), echelon (a diagonal trailing off to the right), line (abreast of
        the leader, alternating left and right).

        Args:
            leader: which drone leads (1, 2 or 3)
            gap: metres between neighbouring drones (3 to 50)
            layout: one of column, vee, echelon, line
        """
        count = self._latest().count
        if count and not 1 <= int(leader) <= count:
            return f"Refused: leader must be between 1 and {count}."
        if not MIN_SPACING_M <= gap <= MAX_SPACING_M:
            return f"Refused: gap must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        layout = str(layout).strip().lower()
        if layout not in LAYOUTS:
            return f"Refused: unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}."
        return self._report(self._fleet.fleet_follow(int(leader), float(gap), layout))

    @skill
    def swarm_follow_layout(self, layout: str = "vee", gap: float = 6.0) -> str:
        """Change where the followers sit while following a leader, without changing who leads
        or where the leader is going. Only works in follow-the-leader.

        Layouts: column, vee, echelon, line (see swarm_follow_leader).

        Args:
            layout: one of column, vee, echelon, line
            gap: metres between neighbouring drones (3 to 50)
        """
        layout = str(layout).strip().lower()
        if layout not in LAYOUTS:
            return f"Refused: unknown layout '{layout}'. Choose from: {', '.join(LAYOUTS)}."
        if not MIN_SPACING_M <= gap <= MAX_SPACING_M:
            return f"Refused: gap must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        return self._report(self._fleet.fleet_follow_layout(layout, float(gap)))

    @skill
    def swarm_follow_slot(self, drone: int = 2, behind: float = 6.0, right: float = 0.0) -> str:
        """Put one following drone exactly where you want it relative to the leader's path.
        The other followers stay where they are. Only works in follow-the-leader.

        Args:
            drone: which following drone to move (not the leader)
            behind: metres back along the leader's path (0 is level with the leader, negative is ahead)
            right: metres to the right of the path (negative is left)
        """
        count = self._latest().count
        if count and not 1 <= int(drone) <= count:
            return f"Refused: drone must be between 1 and {count}."
        return self._report(self._fleet.fleet_follow_slot(int(drone), float(behind), float(right)))
