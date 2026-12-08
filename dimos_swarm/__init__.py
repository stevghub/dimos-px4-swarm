"""dimos_swarm: fly several PX4 drones as one group, with or without DimOS.

`Fleet` and the behaviours need only pymavlink. The DimOS pieces
(`swarm_module`, `blueprint`) are imported separately so the core can be
tested without DimOS installed.
"""
from .fleet import Fleet, default_connections

__all__ = ["Fleet", "default_connections"]
__version__ = "0.1.0"
