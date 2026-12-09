import itertools
import math

import pytest
from conftest import FakeFleet

from dimos_swarm import geo
from dimos_swarm.behaviors import (
    SHAPES,
    FollowLeader,
    Formation,
    GoHome,
    Hold,
    Orbit,
    shape_slots,
)


def gap(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# ---- formation shapes -----------------------------------------------------------

@pytest.mark.parametrize("shape", SHAPES)
@pytest.mark.parametrize("count", [1, 2, 3, 4, 5, 7])
def test_every_shape_gives_one_slot_per_drone_and_keeps_them_apart(shape, count):
    slots = shape_slots(shape, count, 6.0)
    assert len(slots) == count
    for a, b in itertools.combinations(slots, 2):
        assert gap(a, b) >= 6.0 - 1e-6, f"{shape} with {count} drones puts two closer than the spacing"


@pytest.mark.parametrize("shape", [s for s in SHAPES if s != "x"])
def test_shapes_are_centred_on_their_middle(shape):
    slots = shape_slots(shape, 3, 6.0)
    assert sum(s[0] for s in slots) == pytest.approx(0.0, abs=1e-9)
    assert sum(s[1] for s in slots) == pytest.approx(0.0, abs=1e-9)


def test_line_is_side_by_side_and_column_is_nose_to_tail():
    line = shape_slots("line", 3, 6.0)
    assert [s[0] for s in line] == pytest.approx([0, 0, 0])
    assert [s[1] for s in line] == pytest.approx([-6, 0, 6])
    column = shape_slots("column", 3, 6.0)
    assert [s[1] for s in column] == pytest.approx([0, 0, 0])
    assert [s[0] for s in column] == pytest.approx([6, 0, -6])   # drone 1 in front


def test_vee_has_drone_1_at_the_point():
    vee = shape_slots("vee", 3, 6.0)
    assert vee[0][0] > vee[1][0] and vee[0][0] > vee[2][0]      # furthest forward
    assert vee[1][1] == pytest.approx(-vee[2][1])               # wingmen mirror each other
    assert vee[1][1] < 0 < vee[2][1]                            # drone 2 left, drone 3 right


def test_ring_of_three_is_an_equilateral_triangle():
    ring = shape_slots("ring", 3, 6.0)
    sides = [gap(a, b) for a, b in itertools.combinations(ring, 2)]
    assert sides == pytest.approx([6.0, 6.0, 6.0])


def test_x_with_five_drones_is_a_full_x():
    x = shape_slots("x", 5, 6.0)
    assert x[0] == (0.0, 0.0)                                   # drone 1 in the centre
    quadrants = {(f > 0, r > 0) for f, r in x[1:]}
    assert len(quadrants) == 4                                  # one arm in each quadrant
    for f, r in x[1:]:
        assert abs(f) == pytest.approx(abs(r))                  # arms are true diagonals
        assert math.hypot(f, r) == pytest.approx(6.0)


def test_x_with_three_drones_is_the_centre_and_two_front_arms():
    x = shape_slots("x", 3, 6.0)
    assert x[0] == (0.0, 0.0)
    assert x[1][0] > 0 and x[1][1] < 0      # front-left
    assert x[2][0] > 0 and x[2][1] > 0      # front-right


def test_unknown_shape_is_rejected():
    with pytest.raises(ValueError, match="star"):
        shape_slots("star", 3, 6.0)


# ---- formation behaviour ---------------------------------------------------------

def test_formation_forms_around_where_the_fleet_is(three_on_a_line):
    formation = Formation("line", 6.0, heading=0.0)
    formation.start(three_on_a_line)
    assert formation.center == pytest.approx((0.0, 3.0))        # the middle of 0, 3, 6 east
    targets = formation.targets(three_on_a_line, 0.05)
    assert [t.east for t in targets] == pytest.approx([-3.0, 3.0, 9.0])
    assert [t.alt for t in targets] == [10.0, 13.0, 16.0]       # each on its own layer


def test_formation_moves_as_a_rigid_shape(three_on_a_line):
    formation = Formation("vee", 6.0, heading=0.0, speed=2.0)
    formation.start(three_on_a_line)
    before = formation.targets(three_on_a_line, 0.0)
    formation.move_by(100.0, 0.0)
    for _ in range(100):                                        # five seconds
        after = formation.targets(three_on_a_line, 0.05)
    moved = [a.north - b.north for b, a in zip(before, after)]
    assert moved[0] > 5.0
    assert moved == pytest.approx([moved[0]] * 3)               # every drone moved the same distance
    assert [a.east - b.east for b, a in zip(before, after)] == pytest.approx([0.0, 0.0, 0.0])
    # ... and each target reports the same velocity: the formation's cruise speed, due north.
    assert [(t.vel_north, t.vel_east) for t in after] == [pytest.approx((2.0, 0.0))] * 3


def test_formation_speeds_up_gently_instead_of_jumping_to_full_speed(three_on_a_line):
    formation = Formation("line", 6.0, speed=2.0)
    formation.start(three_on_a_line)
    formation.move_by(100.0, 0.0)
    speeds = [formation.targets(three_on_a_line, 0.05)[0].vel_north for _ in range(60)]
    assert speeds[0] < 0.1
    assert all(b - a <= formation.accel * 0.05 + 1e-9 for a, b in zip(speeds, speeds[1:]))
    assert speeds[-1] == pytest.approx(2.0)


def test_formation_stops_at_its_goal(three_on_a_line):
    formation = Formation("line", 6.0, speed=2.0)
    formation.start(three_on_a_line)
    formation.move_by(3.0, 0.0)
    for _ in range(100):
        formation.targets(three_on_a_line, 0.05)
    assert formation.center == pytest.approx((3.0, 3.0))


def test_turning_a_column_east_puts_drone_1_furthest_east(three_on_a_line):
    formation = Formation("column", 6.0, heading=0.0)
    formation.start(three_on_a_line)
    formation.turn_to(90.0)
    targets = formation.targets(three_on_a_line, 0.05)
    assert 0.0 < targets[0].yaw < 5.0            # it swings round; it does not jump
    for _ in range(400):                          # 20 s: more than the turn takes
        targets = formation.targets(three_on_a_line, 0.05)
    assert formation.at_rest()
    assert targets[0].east > targets[1].east > targets[2].east
    assert all(t.yaw == pytest.approx(90.0) for t in targets)


# ---- follow the leader --------------------------------------------------------------

def fly_leader(fleet, follow, legs, step=0.5, speed=2.0):
    """Move the leader (drone 1) along straight legs, calling targets() as it goes. Returns the last targets."""
    targets = None
    for to_north, to_east in legs:
        while True:
            here = fleet.positions[0]
            d_n, d_e = to_north - here[0], to_east - here[1]
            dist = math.hypot(d_n, d_e)
            if dist < 1e-6:
                break
            move = min(step, dist)
            fleet.positions[0] = [here[0] + d_n / dist * move, here[1] + d_e / dist * move]
            fleet.velocities[0] = [d_n / dist * speed, d_e / dist * speed]
            targets = follow.targets(fleet, 0.05)
    return targets


def test_followers_line_up_behind_the_leader_before_it_has_moved():
    fleet = FakeFleet([(50.0, 20.0), (0.0, 0.0), (0.0, 3.0)])
    fleet.links[0].state.heading = 0.0                           # leader facing north
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    targets = follow.targets(fleet, 0.05)
    assert (targets[1].north, targets[1].east) == pytest.approx((44.0, 20.0))   # 6 m behind
    assert (targets[2].north, targets[2].east) == pytest.approx((38.0, 20.0))   # 12 m behind


def test_followers_fly_through_the_corner_the_leader_flew():
    """The point of the change: a follower goes THROUGH the leader's corner, not across it."""
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    # 20 m north, then 5 m east. The leader is now 5 m past the corner at (20, 0).
    targets = fly_leader(fleet, follow, [(20.0, 0.0), (20.0, 5.0)])
    # Follower 1 is 6 m of PATH behind: 5 m back along the east leg, 1 m further down the north leg.
    assert (targets[1].north, targets[1].east) == pytest.approx((19.0, 0.0), abs=0.3)
    # Follower 2 is 12 m of path behind: 7 m down the north leg from the corner.
    assert (targets[2].north, targets[2].east) == pytest.approx((13.0, 0.0), abs=0.3)
    # Straight-line "6 m behind the leader along its course" would have put follower 1 at
    # roughly (20, -1): off the path. Make sure that is not what happened.
    assert abs(targets[1].east) < 0.5


def test_a_follower_faces_along_the_path_not_along_the_leaders_heading():
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    targets = fly_leader(fleet, follow, [(20.0, 0.0), (20.0, 5.0)])
    assert targets[1].yaw < 25.0 or targets[1].yaw > 335.0       # still on the north leg: nose roughly north


def test_a_follower_is_told_to_travel_at_the_leaders_speed_along_the_path():
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    targets = fly_leader(fleet, follow, [(30.0, 0.0)], speed=2.0)
    assert (targets[1].vel_north, targets[1].vel_east) == pytest.approx((2.0, 0.0), abs=0.2)


def test_the_trail_still_works_after_a_very_long_flight():
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    targets = fly_leader(fleet, follow, [(400.0, 0.0)])          # more than the 250 m that is remembered
    assert (targets[1].north, targets[1].east) == pytest.approx((394.0, 0.0), abs=0.3)
    assert (targets[2].north, targets[2].east) == pytest.approx((388.0, 0.0), abs=0.3)


def test_a_hovering_leader_keeps_its_last_course():
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0)
    follow.start(fleet)
    follow.course = 45.0
    fleet.velocities[0] = [0.1, -0.1]                            # hover jitter, below the speed threshold
    follow.targets(fleet, 0.05)
    assert follow.course == pytest.approx(45.0)


def test_any_drone_can_lead():
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
    follow = FollowLeader(leader=2, gap=5.0)
    follow.start(fleet)
    targets = follow.targets(fleet, 0.05)
    assert targets[2].east == pytest.approx(6.0)                 # the leader stays put
    assert targets[0].north == pytest.approx(-5.0)               # drone 1 is first in line
    assert targets[1].north == pytest.approx(-10.0)
    with pytest.raises(ValueError):
        FollowLeader(leader=5).start(fleet)


# ---- where the followers sit --------------------------------------------------------

def straight_north_fleet(layout, gap=6.0):
    fleet = FakeFleet([(50.0, 20.0), (0.0, 0.0), (0.0, 3.0)])
    fleet.links[0].state.heading = 0.0
    follow = FollowLeader(leader=0, gap=gap, layout=layout)
    follow.start(fleet)
    return fleet, follow


def test_vee_puts_followers_behind_on_either_side():
    fleet, follow = straight_north_fleet("vee")
    targets = follow.targets(fleet, 0.05)
    d = 6.0 * math.sqrt(0.5)
    assert (targets[1].north, targets[1].east) == pytest.approx((50.0 - d, 20.0 - d))   # drone 2 left
    assert (targets[2].north, targets[2].east) == pytest.approx((50.0 - d, 20.0 + d))   # drone 3 right


def test_line_puts_followers_abreast_of_the_leader():
    fleet, follow = straight_north_fleet("line")
    targets = follow.targets(fleet, 0.05)
    assert (targets[1].north, targets[1].east) == pytest.approx((50.0, 14.0))
    assert (targets[2].north, targets[2].east) == pytest.approx((50.0, 26.0))


def test_echelon_trails_off_diagonally_to_the_right():
    fleet, follow = straight_north_fleet("echelon")
    targets = follow.targets(fleet, 0.05)
    d = 6.0 * math.sqrt(0.5)
    assert (targets[1].north, targets[1].east) == pytest.approx((50.0 - d, 20.0 + d))
    assert (targets[2].north, targets[2].east) == pytest.approx((50.0 - 2 * d, 20.0 + 2 * d))


@pytest.mark.parametrize("layout", ["column", "vee", "echelon", "line"])
def test_every_layout_keeps_the_drones_apart(layout):
    fleet, follow = straight_north_fleet(layout)
    targets = follow.targets(fleet, 0.05)
    spots = [(t.north, t.east) for t in targets]
    for a, b in itertools.combinations(spots, 2):
        assert gap(a, b) >= 6.0 - 1e-6


def test_the_layout_can_be_changed_while_following():
    fleet, follow = straight_north_fleet("column")
    follow.targets(fleet, 0.05)
    follow.set_layout("line", 8.0)
    targets = follow.targets(fleet, 0.05)
    assert follow.layout == "line" and follow.gap == 8.0
    assert (targets[1].north, targets[1].east) == pytest.approx((50.0, 12.0))
    assert (targets[2].north, targets[2].east) == pytest.approx((50.0, 28.0))


def test_one_drone_can_be_placed_by_hand_and_the_others_stay_put():
    fleet, follow = straight_north_fleet("column")
    before = follow.targets(fleet, 0.05)
    follow.set_slot(1, behind=0.0, right=-10.0)                  # drone 2, level with the leader, 10 m left
    after = follow.targets(fleet, 0.05)
    assert follow.layout == "custom"
    assert (after[1].north, after[1].east) == pytest.approx((50.0, 10.0))
    assert (after[2].north, after[2].east) == pytest.approx((before[2].north, before[2].east))


def test_a_slot_on_top_of_another_drone_or_the_leader_is_refused():
    fleet, follow = straight_north_fleet("column")
    with pytest.raises(ValueError):
        follow.set_slot(1, behind=12.0, right=0.0)               # exactly where drone 3 sits
    with pytest.raises(ValueError):
        follow.set_slot(1, behind=1.0, right=1.0)                # almost on the leader
    with pytest.raises(ValueError):
        follow.set_slot(0, behind=6.0, right=0.0)                # the leader is not a follower
    assert follow.slot(1) == (6.0, 0.0)                          # a refused change changes nothing


def test_unknown_layouts_are_refused():
    with pytest.raises(ValueError):
        FollowLeader(layout="spiral")
    fleet, follow = straight_north_fleet("column")
    with pytest.raises(ValueError):
        follow.set_layout("spiral")


def test_a_sideways_offset_stays_square_to_the_path_on_a_corner():
    """A drone 6 m to the right of a leader flying north then east is on the leader's right at all times."""
    fleet = FakeFleet([(0.0, 0.0), (-6.0, 0.0), (-12.0, 0.0)])
    follow = FollowLeader(leader=0, gap=6.0, layout="line")
    follow.start(fleet)
    targets = fly_leader(fleet, follow, [(30.0, 0.0)])
    # Leader flying north: drone 3 (even follower) is 6 m east, drone 2 is 6 m west.
    assert targets[2].east == pytest.approx(targets[0].east + 6.0, abs=0.3)
    assert targets[1].east == pytest.approx(targets[0].east - 6.0, abs=0.3)


# ---- orbit ------------------------------------------------------------------------------

def _put_drones_on(fleet, targets):
    for i, t in enumerate(targets):
        fleet.positions[i] = [t.north, t.east]


def test_orbit_waits_for_everyone_then_turns_and_stops_after_its_laps():
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
    orbit = Orbit(center=(50.0, 0.0), radius=20.0, speed=2.0, laps=1.0)
    orbit.start(fleet)
    start = orbit.start_points(fleet)
    orbit.targets(fleet, 0.05)
    assert orbit.phase == "joining"
    for _ in range(50):
        assert orbit.targets(fleet, 0.05)[0].north == pytest.approx(start[0].north)   # not turning yet
    _put_drones_on(fleet, start)
    orbit.targets(fleet, 0.05)
    assert orbit.phase == "orbiting"
    lap_time = 2 * math.pi * 20.0 / 2.0
    ticks = 0
    top_speed = 0.0
    while not orbit.finished() and ticks < 10_000:
        targets = orbit.targets(fleet, 0.05)
        top_speed = max(top_speed, math.hypot(targets[0].vel_north, targets[0].vel_east))
        ticks += 1
    assert orbit.finished()
    assert top_speed == pytest.approx(2.0)                      # reached, and never exceeded, its speed
    assert lap_time < ticks * 0.05 < lap_time + 10              # a little longer than a lap at full speed: it eases in and out
    assert orbit.laps_done() == pytest.approx(1.0)
    assert (targets[0].north, targets[0].east) == pytest.approx((start[0].north, start[0].east), abs=1e-6)


def test_orbit_points_are_on_the_circle_evenly_spaced_and_look_inward():
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
    center = (50.0, 10.0)
    orbit = Orbit(center=center, radius=20.0)
    orbit.start(fleet)
    targets = orbit.start_points(fleet)
    bearings = []
    for t in targets:
        assert geo.distance(t.north, t.east, *center) == pytest.approx(20.0)
        assert t.yaw == pytest.approx(geo.bearing_deg(t.north, t.east, *center))
        bearings.append(geo.bearing_deg(*center, t.north, t.east))
    assert (bearings[1] - bearings[0]) % 360 == pytest.approx(120.0)
    assert (bearings[2] - bearings[1]) % 360 == pytest.approx(120.0)
    assert [t.alt for t in targets] == [10.0, 13.0, 16.0]


def test_orbit_velocity_is_along_the_circle_not_toward_or_away_from_the_centre():
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
    center = (50.0, 0.0)
    orbit = Orbit(center=center, radius=20.0, speed=2.0)
    orbit.start(fleet)
    _put_drones_on(fleet, orbit.start_points(fleet))
    for _ in range(100):
        targets = orbit.targets(fleet, 0.05)
    for t in targets:
        outward = (t.north - center[0], t.east - center[1])
        assert outward[0] * t.vel_north + outward[1] * t.vel_east == pytest.approx(0.0, abs=1e-6)
        assert math.hypot(t.vel_north, t.vel_east) == pytest.approx(2.0)


def test_drone_1_joins_on_the_near_side_of_the_circle():
    fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
    orbit = Orbit(center=(50.0, 0.0), radius=20.0)
    orbit.start(fleet)
    first = orbit.targets(fleet, 0.05)[0]
    assert (first.north, first.east) == pytest.approx((30.0, 0.0))   # the point of the circle nearest drone 1


def test_clockwise_and_counter_clockwise_turn_opposite_ways():
    def east_after_a_moment(clockwise):
        fleet = FakeFleet([(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)])
        orbit = Orbit(center=(50.0, 0.0), radius=20.0, speed=2.0, clockwise=clockwise)
        orbit.start(fleet)
        _put_drones_on(fleet, orbit.start_points(fleet))
        for _ in range(20):
            targets = orbit.targets(fleet, 0.05)
        return targets[0].east

    # Drone 1 starts due south of the centre. Clockwise from above, south goes to west.
    assert east_after_a_moment(True) < 0 < east_after_a_moment(False)


def test_orbit_refuses_a_tiny_radius():
    with pytest.raises(ValueError):
        Orbit(center=(0.0, 0.0), radius=2.0)


# ---- hold and go home ------------------------------------------------------------------------

def test_hold_keeps_each_drone_on_its_spot_and_layer(three_on_a_line):
    hold = Hold()
    hold.start(three_on_a_line)
    targets = hold.targets(three_on_a_line, 0.05)
    assert [(t.north, t.east) for t in targets] == [(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)]
    assert [t.alt for t in targets] == [10.0, 13.0, 16.0]


def test_go_home_finishes_only_when_every_drone_is_back_and_stopped():
    fleet = FakeFleet([(40.0, 0.0), (40.0, 3.0), (0.0, 6.0)])
    fleet.home = [(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)]
    home = GoHome()
    targets = home.targets(fleet, 0.05)
    assert [(t.north, t.east) for t in targets] == fleet.home
    assert not home.finished()

    # Over the home points but still flying through at 3 m/s: not arrived.
    # (Regression: flight testing caught the old check calling this "home".)
    fleet.positions = [[0.2, 0.1], [0.0, 3.3], [0.0, 6.0]]
    fleet.velocities = [[-3.0, 0.0], [-3.0, 0.0], [0.0, 0.0]]
    for _ in range(40):
        home.targets(fleet, 0.05)
    assert not home.finished()

    # Stopped, but only for a moment: still not arrived.
    fleet.velocities = [[0.0, 0.0], [0.1, 0.0], [0.0, 0.0]]
    for _ in range(10):
        home.targets(fleet, 0.05)
    assert not home.finished()

    # Stopped and in place for a full second: arrived, and it stays arrived.
    for _ in range(15):
        home.targets(fleet, 0.05)
    assert home.finished()
    fleet.positions = [[1.5, 0.1], [0.0, 3.3], [0.0, 6.0]]
    home.targets(fleet, 0.05)
    assert home.finished()

