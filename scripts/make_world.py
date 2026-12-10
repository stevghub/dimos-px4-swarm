#!/usr/bin/env python3
"""Write worlds/swarm_city.sdf from the building list in dimos_swarm/gazebo_world.py.

    python scripts/make_world.py            write the file
    python scripts/make_world.py --check    exit 1 if the committed file is out of date

Edit the buildings in `swarm_city()`, run this, commit both.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from dimos_swarm import gazebo_world  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="only compare, do not write")
    args = parser.parse_args(argv)
    world = gazebo_world.swarm_city()
    path = gazebo_world.WORLDS_DIR / f"{world.name}.sdf"
    text = world.to_sdf()
    if args.check:
        current = path.read_text() if path.is_file() else ""
        if current != text:
            print(f"{path} is out of date. Run scripts/make_world.py.", file=sys.stderr)
            return 1
        print(f"{path} is up to date.")
        return 0
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    print(f"wrote {path}: {len(world.obstacles)} buildings, tallest {world.tallest_text()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
