"""Altitude layers: every drone flies at its own height.

This is not a flight pattern of its own. It is an overlay that applies to
every behaviour: whatever shape the fleet is flying, drone 1 uses layer 1,
drone 2 layer 2, and so on.

It is also the swarm's main collision protection. When the fleet changes
shape, each drone flies a straight line to its new slot, and those lines can
cross. If the drones are on different layers, crossing paths pass over and
under each other instead of meeting.
"""
from __future__ import annotations

MIN_ALTITUDE_M = 2.0
MAX_ALTITUDE_M = 120.0   # 400 ft, the usual legal ceiling for small drones

# One rule for "are two drones separated by height?", used everywhere:
#
#   SAFE_GAP_M       layers at least this far apart protect crossing paths. Anything closer
#                    counts as sharing a height: the fleet separates the drones before it lets
#                    their paths cross, and only allows it at all in a rigid shape.
#   MIN_VERTICAL_M   the fleet's proximity check treats two drones closer than this in height
#                    as being on one level. It is smaller than SAFE_GAP_M on purpose: a drone
#                    holds its height to within a few tenths of a metre, so layers that are
#                    SAFE_GAP_M apart stay outside this band while they fly.
SAFE_GAP_M = 2.0
MIN_VERTICAL_M = 1.5


def stacked(base: float, step: float, count: int) -> list[float]:
    """Evenly spaced layers: base, base + step, base + 2 * step, ..."""
    return [base + step * i for i in range(count)]


def shares_height(altitudes: list[float]) -> bool:
    """Are any two drones too close in height for crossing paths to be safe? True for a level formation."""
    ordered = sorted(altitudes)
    return any(b - a < SAFE_GAP_M - 1e-9 for a, b in zip(ordered, ordered[1:]))


def spread(altitudes: list[float], step: float = 3.0, floor: float = 0.0) -> list[float]:
    """Separate layers around the same average height: the way out of "all at one height".

    The drones keep their order (the lowest stays lowest) so nobody has to cross
    another's height to get there. `floor` is the lowest height allowed (above the tallest thing around).
    """
    count = len(altitudes)
    mean = sum(altitudes) / count
    order = sorted(range(count), key=lambda i: (altitudes[i], i))
    base = mean - step * (count - 1) / 2
    base = min(base, MAX_ALTITUDE_M - step * (count - 1))      # the top layer stays under the ceiling ...
    base = max(MIN_ALTITUDE_M + 1.0, floor, base)              # ... unless that would put the bottom one too low
    layers = [0.0] * count
    for rank, i in enumerate(order):
        layers[i] = base + step * rank
    return layers


def check(altitudes: list[float], count: int) -> tuple[bool, str]:
    """Are these altitudes usable? Returns (ok, message). The message may be a warning."""
    if len(altitudes) != count:
        return False, f"Need {count} altitudes, one per drone, got {len(altitudes)}."
    for i, alt in enumerate(altitudes):
        if not MIN_ALTITUDE_M <= alt <= MAX_ALTITUDE_M:
            return False, f"Drone {i + 1}: {alt:g} m is outside {MIN_ALTITUDE_M:g}-{MAX_ALTITUDE_M:g} m."
    ordered = sorted(altitudes)
    gaps = [b - a for a, b in zip(ordered, ordered[1:])]
    if gaps and min(gaps) < SAFE_GAP_M - 1e-9:
        return True, (
            f"Warning: some layers are less than {SAFE_GAP_M:g} m apart, so those drones count as sharing "
            "a height: the swarm separates them again before any move in which paths can cross."
        )
    return True, ""
