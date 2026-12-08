"""GPS: coordinates in and out of the shared frame, fix quality, and GPS navigation targets."""
import time

import pytest

from dimos_swarm import Fleet, geo
from dimos_swarm.behaviors import FollowLeader, Formation
from dimos_swarm.px4_link import DroneState

ORIGIN = (47.397742, 8.545594)


def make_fleet() -> Fleet:
    fleet = Fleet()                  # no connect(): nothing is opened
    fleet.origin = ORIGIN
    for i in range(fleet.count):
        state = fleet.links[i].state
        state.lat, state.lon = geo.to_lat_lon(0.0, 3.0 * i, *ORIGIN)
        state.amsl_alt = 488.0
        state.gps_fix, state.satellites = 3, 12
        state.last_position_time = time.monotonic()
        fleet.refs[i].north, fleet.refs[i].east = 0.0, 3.0 * i
    fleet.home = [(0.0, 3.0 * i) for i in range(fleet.count)]
    return fleet


@pytest.mark.parametrize(
    "lat, lon, ok",
    [(47.39, 8.54, True), (-33.86, 151.21, True), (0.0, 0.0, False), (91.0, 8.5, False), (47.0, 181.0, False)],
)
def test_valid_lat_lon(lat, lon, ok):
    assert geo.valid_lat_lon(lat, lon) is ok


def test_coordinates_are_printed_to_about_a_centimetre():
    assert geo.format_lat_lon(47.3977419999, 8.5455940001) == "47.3977420, 8.5455940"


def test_fix_quality_in_words():
    state = DroneState()
    assert state.gps_fix_name == "not reported" and state.gps_ok      # unknown: leave it to PX4's own checks
    state.gps_fix = 1
    assert state.gps_fix_name == "no fix" and not state.gps_ok
    state.gps_fix = 3
    assert state.gps_fix_name == "3D fix" and state.gps_ok
    state.gps_fix = 6
    assert state.gps_fix_name == "RTK fixed" and state.gps_ok


def test_fleet_reports_each_drones_gps_location():
    fleet = make_fleet()
    lat, lon, amsl = fleet.gps(1)
    assert (lat, lon) == pytest.approx(geo.to_lat_lon(0.0, 3.0, *ORIGIN))
    assert amsl == 488.0
    fleet.links[2].state.lat = None
    assert fleet.gps(2) is None                                        # no fix yet


def test_gps_and_metres_convert_both_ways_through_the_fleet():
    fleet = make_fleet()
    lat, lon = fleet.to_lat_lon(120.0, -45.0)
    assert fleet.to_north_east(lat, lon) == pytest.approx((120.0, -45.0), abs=1e-6)
    assert fleet.to_north_east(*ORIGIN) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_centre_is_the_middle_of_the_drones():
    assert make_fleet().center() == pytest.approx((0.0, 3.0), abs=1e-4)


def test_gps_report_names_every_drone_the_fix_and_the_origin():
    text = make_fleet().gps_text()
    assert "drone 1: 47.3977420, 8.5455940" in text
    assert text.count("3D fix, 12 satellites") == 3
    assert "488.0 m above sea level" in text
    assert "swarm origin (drone 1's start): 47.3977420, 8.5455940" in text
    assert "swarm centre now:" in text


def test_takeoff_is_refused_without_a_3d_fix():
    fleet = make_fleet()
    fleet.links[1].state.gps_fix = 1
    ok, message = fleet.takeoff()
    assert not ok
    assert "drone 2 (no fix)" in message
    assert not fleet.flying()


def test_go_to_gps_moves_a_formation_centre_to_the_coordinate():
    fleet = make_fleet()
    formation = Formation("line", 6.0)
    fleet.set_behavior(formation)
    lat, lon = fleet.to_lat_lon(80.0, 40.0)
    what = fleet.go_to_gps(lat, lon)
    assert "line" in what
    assert formation.center_goal == pytest.approx((80.0, 40.0), abs=1e-6)


def test_go_to_gps_sends_the_leader_in_follow_mode():
    fleet = make_fleet()
    follow = FollowLeader(leader=1)
    fleet.set_behavior(follow)
    lat, lon = fleet.to_lat_lon(-30.0, 10.0)
    what = fleet.go_to_gps(lat, lon)
    assert "drone 2 leading" in what
    assert follow.goal == pytest.approx((-30.0, 10.0), abs=1e-6)


def test_go_to_gps_forms_a_vee_first_when_the_swarm_is_doing_something_else():
    fleet = make_fleet()
    lat, lon = fleet.to_lat_lon(50.0, 3.0)                              # due north of the group's centre
    fleet.go_to_gps(lat, lon)
    assert isinstance(fleet.behavior, Formation)
    assert fleet.behavior.shape == "vee"
    assert fleet.behavior.heading == pytest.approx(0.0, abs=0.01)       # the vee points at where it is going
    assert fleet.behavior.center_goal == pytest.approx((50.0, 3.0), abs=1e-6)
