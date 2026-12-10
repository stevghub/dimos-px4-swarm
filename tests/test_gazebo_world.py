"""The Gazebo city world: the file, the tallest-point answer it gives, and the swarm's own plans flown against it.

No Gazebo and no drones. "Flown against" means: the swarm's real planners (altitude layers, orbit targets, the
fleet module's tallest-point rule) produce their points and every point is checked against the buildings in the
world file. It shows the plans are clear of the buildings; it does not show Gazebo loads the world (see the
STATUS note in scripts/sim_gazebo.sh).
"""
import math
import os
import stat
import subprocess
import threading
from pathlib import Path

import pytest

from conftest import FakeFleet
from dimos_swarm import altitude_layers, gazebo_world
from dimos_swarm.behaviors import Orbit
from dimos_swarm.simulator import SimulatorProcess, SimulatorSettings, worlds
from test_levelling import sim_module

REPO = Path(__file__).resolve().parent.parent
WORLD = gazebo_world.load("swarm_city")


# ---- the file ----------------------------------------------------------------------------

def test_the_committed_world_file_matches_the_building_list():
    assert (REPO / "worlds" / "swarm_city.sdf").read_text() == gazebo_world.swarm_city().to_sdf()
    made = subprocess.run(["python3", str(REPO / "scripts" / "make_world.py"), "--check"], capture_output=True, text=True)
    assert made.returncode == 0, made.stderr


def test_reading_the_file_gives_back_the_buildings():
    assert {o.name for o in WORLD.obstacles} == {o.name for o in gazebo_world.swarm_city().obstacles}
    tower = next(o for o in WORLD.obstacles if o.name == "tower_a")
    assert (tower.north, tower.east, tower.height, tower.size_east, tower.size_north) == (60, 0, 42, 20, 20)
    assert WORLD.name == "swarm_city" and (WORLD.lat, WORLD.lon) == (47.397971, 8.546164)


def test_the_file_has_the_systems_px4_reads_from_gazebo():
    text = (REPO / "worlds" / "swarm_city.sdf").read_text()
    for plugin in ("physics", "scene-broadcaster", "imu", "air-pressure", "navsat", "magnetometer", "sensors"):
        assert f"gz-sim-{plugin}-system" in text, plugin


def test_the_tallest_thing_is_the_thin_mast_not_the_big_tower():
    top = WORLD.tallest()
    assert top.name == "radio_mast" and WORLD.tallest_height() == 55.0
    assert max(o.height for o in WORLD.obstacles if o.kind == "box") == 42.0
    assert "radio_mast" in WORLD.tallest_text() and "55 m" in WORLD.tallest_text()


def test_drones_start_clear_of_every_building():
    for east in (0.0, 3.0, 6.0):
        assert WORLD.point_problem(0.0, east, 1.0) == ""


# ---- the geometry checks themselves -------------------------------------------------------

def test_a_drone_beside_or_inside_a_building_below_its_roof_is_a_problem():
    assert "inside 'tower_a'" in WORLD.point_problem(60.0, 0.0, 20.0)
    assert "tower_a" in WORLD.point_problem(60.0, 12.0, 20.0)      # 2 m from the 10 m half-width wall
    assert WORLD.point_problem(60.0, 20.0, 20.0) == ""             # 10 m from the wall


def test_five_metres_over_the_roof_is_clear_and_four_is_not():
    assert WORLD.point_problem(60.0, 0.0, 47.0) == ""
    assert WORLD.point_problem(60.0, 0.0, 46.0) != ""


def test_a_straight_flight_into_a_building_is_caught_and_one_over_it_is_not():
    assert "tower_a" in WORLD.path_problem((0.0, 0.0, 20.0), (80.0, 0.0, 20.0))
    assert WORLD.path_problem((0.0, 0.0, 47.0), (80.0, 0.0, 47.0)) == ""


def test_a_turned_box_is_measured_along_its_own_walls():
    box = gazebo_world.Obstacle("b", "box", north=0, east=0, height=10, size_north=2, size_east=20, yaw_deg=90)
    assert box.horizontal_distance(8.0, 0.0) == pytest.approx(0.0)    # turned a quarter: the long side now runs north
    assert box.horizontal_distance(0.0, 8.0) == pytest.approx(7.0)


# ---- the swarm's rule, answered from the world --------------------------------------------

def test_a_tallest_point_taken_from_the_big_tower_alone_is_accepted_but_is_too_low_for_the_mast():
    module = sim_module()
    module.swarm_set_tallest_point(42.0)                       # a person who only looked at the buildings in front
    assert module.swarm_takeoff(47.0, 3.0).startswith("Airborne")
    # ...and 47 m is exactly what the world says is NOT clear of the mast:
    assert "radio_mast" in WORLD.point_problem(-40.0, 70.0, 47.0)


def test_with_the_height_from_the_world_the_swarm_flies_clear_of_everything():
    module = sim_module()
    module.swarm_set_tallest_point(WORLD.tallest_height())      # 55 m, as the world file says
    assert module.swarm_takeoff(40.0, 3.0).startswith("Refused:")
    assert module.swarm_takeoff(60.0, 3.0).startswith("Airborne")
    layers = module.fleet.takeoffs[-1]
    assert layers == [60.0, 63.0, 66.0]
    assert all(WORLD.point_problem(o.north, o.east, alt) == "" for o in WORLD.obstacles for alt in layers)


def test_levelling_off_keeps_the_layers_above_the_mast():
    layers = altitude_layers.spread([20.0, 20.0, 20.0], floor=WORLD.tallest_height() + gazebo_world.CLEARANCE_M)
    assert min(layers) >= 60.0 and altitude_layers.check(layers, 3)[0]


# ---- the swarm's flights, point by point --------------------------------------------------

def orbit_points(center, radius, altitudes, laps=1.0):
    """Every point the real Orbit behaviour asks the three drones to fly, joining and all."""
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)], altitudes)
    orbit = Orbit(center=center, radius=radius, speed=5.0, laps=laps)
    orbit.start(fleet)
    points = []
    for _ in range(4000):
        targets = orbit.targets(fleet, 0.2)
        points.extend((t.north, t.east, t.alt) for t in targets)
        for i, t in enumerate(targets):           # the drones are where they were told: the orbit may begin
            fleet.positions[i] = [t.north, t.east]
        if orbit.finished():
            break
    return points


def test_orbiting_the_tower_at_the_layers_from_the_world_never_meets_a_building():
    layers = [60.0, 63.0, 66.0]
    points = orbit_points(center=(60.0, 0.0), radius=25.0, altitudes=layers)
    assert len(points) > 300
    assert [p for p in points if WORLD.point_problem(*p)] == []


def test_orbiting_the_tower_low_would_hit_it_which_is_what_the_check_is_for():
    points = orbit_points(center=(60.0, 0.0), radius=12.0, altitudes=[10.0, 13.0, 16.0])
    assert [p for p in points if WORLD.point_problem(*p)] != []


def test_the_orbit_circle_is_clear_at_the_height_of_the_tower_if_the_radius_leaves_room():
    assert WORLD.circle_problem((60.0, 0.0), 25.0, 20.0) == ""          # 25 m out: 15 m from the walls
    assert "tower_a" in WORLD.circle_problem((60.0, 0.0), 12.0, 20.0)   # 12 m out: the corners are in the way


def test_every_drones_way_home_from_the_top_of_the_tower_orbit_is_clear():
    layers = [60.0, 63.0, 66.0]
    for east in (0.0, 3.0, 6.0):
        for bearing in range(0, 360, 30):
            a = math.radians(bearing)
            start = (60.0 + 25.0 * math.cos(a), 25.0 * math.sin(a), layers[int(east // 3)])
            assert WORLD.path_problem(start, (0.0, east, layers[int(east // 3)])) == ""


# ---- the simulator module asks for this world ---------------------------------------------

def test_the_simulator_passes_the_world_to_the_launch_script_and_reads_its_tallest_point():
    sim = SimulatorProcess(SimulatorSettings(kind="gazebo", world="swarm_city", headless=True, check_tool=""))
    assert sim.environment()["WORLD"] == "swarm_city"
    assert "radio_mast" in sim.world_text() and "55 m" in sim.world_text()
    assert "swarm_city" in worlds()


def test_an_unknown_world_is_refused_with_the_ones_that_exist():
    sim = SimulatorProcess(SimulatorSettings(kind="gazebo", world="atlantis", headless=True, check_tool=""))
    problem = sim.preflight()
    assert "atlantis" in problem and "swarm_city" in problem


def test_pxs_own_world_and_the_other_simulator_have_nothing_to_read():
    assert SimulatorProcess(SimulatorSettings(kind="gazebo", world="default")).world_text() == ""
    assert SimulatorProcess(SimulatorSettings(kind="sih")).world_text() == ""


def test_a_cancelled_start_launches_nothing_and_a_cancelled_wait_ends_early(tmp_path):
    sim = SimulatorProcess(SimulatorSettings(kind="sih", log_dir=str(tmp_path), check_tool=""))
    cancel = threading.Event()
    cancel.set()
    assert sim.start(cancel) == "Start cancelled."
    assert not sim.running()
    assert sim.wait_ready(timeout=30, cancel=cancel) is False


# ---- the launch script, with a stand-in PX4 ------------------------------------------------

def test_the_launch_script_installs_the_world_and_tells_px4_which_one(tmp_path):
    px4 = tmp_path / "PX4-Autopilot"
    (px4 / "Tools" / "simulation" / "gz" / "worlds").mkdir(parents=True)
    binary = px4 / "build" / "px4_sitl_default" / "bin" / "px4"
    binary.parent.mkdir(parents=True)
    (px4 / "Makefile").write_text("px4_sitl:\n\t@echo built\n")
    seen = tmp_path / "seen.txt"
    binary.write_text(f'#!/usr/bin/env bash\necho "world=$PX4_GZ_WORLD worlds=$PX4_GZ_WORLDS" >> {seen}\n'
                      'echo "Startup script returned successfully"\nsleep 1\n')
    binary.chmod(binary.stat().st_mode | stat.S_IEXEC)
    env = dict(os.environ, PX4_DIR=str(px4), COUNT="1", ASK_START="0", LOG_DIR=str(tmp_path / "logs"), HEADLESS="1")
    env.pop("WORLD", None)
    done = subprocess.run(["bash", str(REPO / "scripts" / "sim_gazebo.sh")], env=env, capture_output=True, text=True, timeout=60)
    assert "drone(s) running in Gazebo (world: swarm_city)" in done.stdout, done.stdout + done.stderr
    assert (px4 / "Tools/simulation/gz/worlds/swarm_city.sdf").read_text() == (REPO / "worlds/swarm_city.sdf").read_text()
    assert seen.read_text().startswith(f"world=swarm_city worlds={px4}/Tools/simulation/gz/worlds")


def test_the_launch_script_refuses_a_world_that_does_not_exist(tmp_path):
    px4 = tmp_path / "PX4-Autopilot"
    px4.mkdir()
    env = dict(os.environ, PX4_DIR=str(px4), COUNT="1", ASK_START="0", WORLD="atlantis")
    done = subprocess.run(["bash", str(REPO / "scripts" / "sim_gazebo.sh")], env=env, capture_output=True, text=True, timeout=30)
    assert done.returncode != 0 and "World 'atlantis' not found" in done.stderr
