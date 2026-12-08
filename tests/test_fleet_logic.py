"""The fleet's own logic, tested without sockets: speed limits and the separation check."""
import math

import pytest

from dimos_swarm import Fleet, geo
from dimos_swarm.behaviors.base import Target
from dimos_swarm.fleet import Reference, default_connections

ORIGIN = (47.397742, 8.545594)


def make_fleet(**kwargs) -> Fleet:
    fleet = Fleet(**kwargs)          # no connect(): nothing is opened
    fleet.origin = ORIGIN
    return fleet


def place(fleet: Fleet, i: int, north: float, east: float, alt: float, vel=(0.0, 0.0), armed=True) -> None:
    state = fleet.links[i].state
    state.lat, state.lon = geo.to_lat_lon(north, east, *ORIGIN)
    state.rel_alt = alt
    state.vel_north, state.vel_east = vel
    state.armed = armed


def test_default_connections_follow_px4s_port_numbering():
    assert default_connections(3) == ["udpin:0.0.0.0:14540", "udpin:0.0.0.0:14541", "udpin:0.0.0.0:14542"]


def run_reference(fleet: Fleet, ref: Reference, target: Target, seconds: float, dt: float = 0.05):
    """Step a reference for a while and return its horizontal speed on every tick."""
    speeds = []
    for _ in range(int(seconds / dt)):
        fleet._advance_reference(ref, target, dt)
        speeds.append(math.hypot(ref.vel_north, ref.vel_east))
    return speeds


def test_reference_respects_the_speed_and_acceleration_limits():
    fleet = make_fleet(max_speed=4.0, max_climb=1.5, max_accel=1.5)
    ref = Reference()
    speeds = run_reference(fleet, ref, Target(north=200.0, east=0.0, alt=50.0), seconds=6.0)
    assert max(speeds) == pytest.approx(4.0)                    # reaches the limit ...
    assert all(v <= 4.0 + 1e-9 for v in speeds)                 # ... and never passes it
    assert speeds[0] < 0.2                                      # starts gently
    assert all(b - a <= 1.5 * 0.05 + 1e-9 for a, b in zip(speeds, speeds[1:]))
    assert ref.vel_up == pytest.approx(1.5)
    assert ref.alt == pytest.approx(1.5 * 6.0, rel=0.02)


def test_reference_slows_down_and_stops_exactly_on_the_target_without_overshoot():
    fleet = make_fleet(max_speed=4.0, max_accel=1.5)
    ref = Reference()
    target = Target(north=30.0, east=0.0, alt=0.0)
    furthest = 0.0
    top_speed = 0.0
    speed_one_metre_out = None
    for _ in range(600):
        fleet._advance_reference(ref, target, 0.05)
        furthest = max(furthest, ref.north)
        top_speed = max(top_speed, ref.vel_north)
        if speed_one_metre_out is None and ref.north >= 29.0:
            speed_one_metre_out = ref.vel_north
    assert furthest <= 30.0 + 1e-9                              # never went past it
    assert (ref.north, ref.east) == pytest.approx((30.0, 0.0))
    assert ref.vel_north == pytest.approx(0.0)
    assert top_speed == pytest.approx(4.0)                      # it did get up to full speed ...
    assert speed_one_metre_out < 2.0                            # ... and had braked well before arriving


def test_reference_stops_exactly_on_a_nearby_target():
    fleet = make_fleet()
    ref = Reference()
    target = Target(north=1.0, east=-1.0, alt=2.0)
    for _ in range(200):
        fleet._advance_reference(ref, target, 0.05)
    assert (ref.north, ref.east, ref.alt) == pytest.approx((1.0, -1.0, 2.0))
    assert (ref.vel_north, ref.vel_east, ref.vel_up) == pytest.approx((0.0, 0.0, 0.0))


def test_reference_moves_in_a_straight_line():
    fleet = make_fleet()
    ref = Reference()
    target = Target(north=30.0, east=40.0, alt=0.0)
    for _ in range(40):
        fleet._advance_reference(ref, target, 0.05)
        assert ref.east / ref.north == pytest.approx(40.0 / 30.0)


def test_reference_rides_along_with_a_moving_target():
    """A drone sitting on a target that moves at 2 m/s should move at 2 m/s too, with no lag."""
    fleet = make_fleet(max_speed=4.0)
    ref = Reference(north=0.0, east=0.0)
    north = 0.0
    for _ in range(100):
        north += 2.0 * 0.05
        fleet._advance_reference(ref, Target(north=north, east=0.0, alt=0.0, vel_north=2.0), 0.05)
        assert ref.north == pytest.approx(north, abs=1e-6)
        assert ref.vel_north == pytest.approx(2.0, abs=1e-6)


def test_reference_catches_up_with_a_moving_target_without_breaking_the_speed_limit():
    fleet = make_fleet(max_speed=4.0)
    ref = Reference(north=-20.0, east=0.0)                      # starts 20 m behind
    north = 0.0
    for _ in range(600):
        north += 2.0 * 0.05
        fleet._advance_reference(ref, Target(north=north, east=0.0, alt=0.0, vel_north=2.0), 0.05)
        assert math.hypot(ref.vel_north, ref.vel_east) <= 4.0 + 1e-9
    assert ref.north == pytest.approx(north, abs=0.01)


def test_yaw_turns_the_short_way_and_no_faster_than_its_limit():
    fleet = make_fleet(max_yaw_rate=60.0)
    ref = Reference(yaw=350.0)
    fleet._advance_reference(ref, Target(0.0, 0.0, 0.0, yaw=10.0), 0.1)
    assert ref.yaw == pytest.approx(356.0)        # +6 degrees through north, not -340 the long way
    for _ in range(20):
        fleet._advance_reference(ref, Target(0.0, 0.0, 0.0, yaw=10.0), 0.1)
    assert ref.yaw == pytest.approx(10.0)


def test_no_climb_before_arming():
    fleet = make_fleet()
    ref = Reference(on_ground_wait=True)
    fleet._advance_reference(ref, Target(north=10.0, east=10.0, alt=10.0), 1.0)
    assert (ref.north, ref.east, ref.alt) == (0.0, 0.0, 0.0)


def test_drones_far_apart_are_not_a_conflict():
    fleet = make_fleet()
    place(fleet, 0, 0, 0, 10)
    place(fleet, 1, 0, 6, 10)
    place(fleet, 2, 0, 12, 10)
    assert fleet._conflict() is None


def test_two_drones_too_close_on_the_same_layer_are_a_conflict():
    fleet = make_fleet(min_horizontal=2.0)
    place(fleet, 0, 0, 0, 10)
    place(fleet, 1, 0, 1.5, 10.5)
    place(fleet, 2, 0, 30, 10)
    conflict = fleet._conflict()
    assert conflict is not None and conflict[:2] == (0, 1)


def test_height_separates_drones_that_are_close_horizontally():
    fleet = make_fleet(min_vertical=1.5)
    place(fleet, 0, 0, 0, 10)
    place(fleet, 1, 0, 0.5, 13)      # almost directly above, 3 m higher
    place(fleet, 2, 0, 30, 16)
    assert fleet._conflict() is None


def test_fast_closing_drones_are_stopped_early():
    fleet = make_fleet(min_horizontal=2.0, reaction_time=1.5)
    place(fleet, 0, 0, 0, 10, vel=(0.0, 3.0))     # flying east at 3 m/s
    place(fleet, 1, 0, 9, 10, vel=(0.0, -3.0))    # flying west at 3 m/s: closing at 6 m/s
    place(fleet, 2, 50, 0, 10)
    conflict = fleet._conflict()                  # 9 m apart, but 2 + 6 * 1.5 = 11 m is the limit
    assert conflict is not None
    assert conflict[4] == pytest.approx(6.0, abs=0.01)


def test_drones_flying_apart_are_not_stopped_early():
    fleet = make_fleet(min_horizontal=2.0, reaction_time=1.5)
    place(fleet, 0, 0, 0, 10, vel=(0.0, -3.0))
    place(fleet, 1, 0, 3, 10, vel=(0.0, 3.0))     # 3 m apart and separating
    place(fleet, 2, 50, 0, 10)
    assert fleet._conflict() is None


def test_drones_on_the_ground_are_ignored():
    fleet = make_fleet()
    place(fleet, 0, 0, 0, 0.0, armed=False)
    place(fleet, 1, 0, 0.5, 0.0, armed=False)     # parked next to each other
    place(fleet, 2, 0, 1.0, 0.0, armed=False)
    assert fleet._conflict() is None
    assert fleet.closest_pair() is None


def test_not_settled_in_the_instant_after_a_move_command(three_on_a_line):
    """Regression: found in flight testing. Straight after move_to nothing has moved yet,
    so position and speed alone would say "arrived". The behaviour must say it is not at rest."""
    from dimos_swarm.behaviors import FollowLeader, Formation

    formation = Formation("line", 6.0)
    formation.start(three_on_a_line)
    assert formation.at_rest()
    formation.move_to(50.0, 0.0)
    assert not formation.at_rest()
    for _ in range(2000):
        formation.targets(three_on_a_line, 0.05)
    assert formation.at_rest()

    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(three_on_a_line)
    assert follow.at_rest()
    follow.lead_by(20.0, 0.0)
    assert not follow.at_rest()
