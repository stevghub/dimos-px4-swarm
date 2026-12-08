"""FollowLeaderModule: the agent's skill for follow-the-leader.

The behaviour itself is in `dimos_swarm/behaviors/follow_leader.py`. Once it is
running, the leader is moved with `swarm_move`, `swarm_goto_gps` or
`swarm_goto_place`, and the others trail it.
"""
from __future__ import annotations

from dimos.agents.annotation import skill

from .base import SwarmSkillModule
from .fleet_module import MAX_SPACING_M, MIN_SPACING_M


class FollowLeaderModule(SwarmSkillModule):
    """Skill: swarm_follow_leader."""

    @skill
    def swarm_follow_leader(self, leader: int = 1, gap: float = 6.0) -> str:
        """Switch to follow-the-leader: one drone leads and the others line up behind it,
        tracking where it actually is. Then use swarm_move (or swarm_goto_gps, or
        swarm_goto_place) to send the leader somewhere.

        Args:
            leader: which drone leads (1, 2 or 3)
            gap: metres between each drone and the one in front (3 to 50)
        """
        count = self._latest().count
        if count and not 1 <= int(leader) <= count:
            return f"Refused: leader must be between 1 and {count}."
        if not MIN_SPACING_M <= gap <= MAX_SPACING_M:
            return f"Refused: gap must be {MIN_SPACING_M:g} to {MAX_SPACING_M:g} m."
        return self._report(self._fleet.fleet_follow(int(leader), float(gap)))
