#!/usr/bin/env python3
"""Find a place by name for the simulator's start point (used by sim_sih.sh; standard library only).

    python3 scripts/find_start.py "Golden Gate Bridge"
    python3 scripts/find_start.py "1600 Amphitheatre Parkway, Mountain View"

Looks the words up the way the swarm does (your place book, then Google Maps if GOOGLE_MAPS_API_KEY is set,
then OpenStreetMap). On success it prints one line: latitude, longitude, source and the full name, separated by
tabs. On failure it prints the reason to stderr and exits 1.
"""
from __future__ import annotations

import importlib
import sys
import types
from pathlib import Path

PACKAGE = Path(__file__).resolve().parent.parent / "dimos_swarm"


def load_places():
    """Import dimos_swarm.places without importing the flying code (and its MAVLink library) beside it."""
    if "dimos_swarm" not in sys.modules:
        stub = types.ModuleType("dimos_swarm")
        stub.__path__ = [str(PACKAGE)]
        sys.modules["dimos_swarm"] = stub
    return importlib.import_module("dimos_swarm.places")


def main(argv: list[str], fetch=None) -> int:
    query = " ".join(argv).strip()
    if not query:
        print("No place was given.", file=sys.stderr)
        return 1
    places = load_places()
    try:
        found = places._find_place(query, fetch=fetch)
    except places.PlaceLookupError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    name = (found.address or found.name).replace("\t", " ").replace("\n", " ")
    print(f"{found.lat:.6f}\t{found.lon:.6f}\t{found.source}\t{name}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
