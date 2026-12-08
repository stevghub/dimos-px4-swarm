"""Swarm behaviours. Each one decides where every drone should be; the fleet flies them there."""
from .base import Behavior, Hold, Target
from .follow_leader import FollowLeader
from .formation import SHAPES, Formation, shape_slots
from .go_home import GoHome
from .orbit import Orbit

__all__ = ["SHAPES", "Behavior", "FollowLeader", "Formation", "GoHome", "Hold", "Orbit", "Target", "shape_slots"]
