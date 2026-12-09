"""The fleet flown against pretend drones that move (tests/closed_loop.py). No simulator, no DimOS.

Each test here is a fault that was found by reading the code and then reproduced, so each
starts from what used to go wrong.
"""
import math
import threading
import time

import pytest

from closed_loop import FakeDrone, Flight, airborne_fleet, fly, fly_until, grounded_fleet, safety_stops
from dimos_swarm import geo
from dimos_swarm.behaviors import FollowLeader, Formation, GoHome, Hold, Orbit
from dimos_swarm.px4_link import PX4_MODES

VEE = lambda: Formation("vee", 6.0, 0.0)  # noqa: E731


def in_formation(shape="vee", spacing=6.0, level_at=None):
    """A fleet that has formed up, optionally brought to one height afterwards. Returns (fleet, formation)."""
    fleet = airborne_fleet()
    formation = Formation(shape, spacing, 0.0)
    fleet.set_behavior(formation)
    assert fly_until(fleet, lambda: fleet.settled(horizontal=1.0), 40.0)
    if level_at is not None:
        assert fleet.level_blocker([level_at] * 3) is None
        fleet.set_altitudes([level_at] * 3)
        fly(fleet, 8.0)
    fleet.events.clear()
    return fleet, formation


# ---- a drone that is no longer ours to fly ------------------------------------------------

def test_a_drone_that_leaves_offboard_is_dropped_and_the_others_freeze():
    """It used to go unnoticed: setpoints kept streaming and the drone still counted as flying."""
    fleet, formation = in_formation()
    lost = fleet.links[1]
    lost.state.main_mode, lost.state.sub_mode = PX4_MODES["RTL"]       # PX4 went to a failsafe, or the pilot took it
    formation.move_to(60.0, 0.0)
    fly(fleet, 1.0)
    sent = lost.setpoints_received
    fly(fleet, 10.0)
    assert lost.setpoints_received == sent                              # nothing more is sent to it
    assert [ref.streaming for ref in fleet.refs] == [True, False, True]
    assert 1 in fleet.dropped and "RTL" in fleet.dropped[1]
    assert any("DRONE 2 DROPPED OUT" in event for event in fleet.events)
    assert isinstance(fleet.behavior, Hold) and safety_stops(fleet)     # the rest stop where they are
    assert lost.modes_asked == []                                       # and its mode is never touched
    assert "NOT UNDER SWARM CONTROL" in fleet.status_text()


def test_a_dropped_drone_does_not_fly_off_when_it_is_armed_again():
    """The old setpoint used to keep streaming, so arming in OFFBOARD later launched the drone at it."""
    fleet, formation = in_formation()
    lost = fleet.links[1]
    lost.state.armed = False
    lost.alt = 0.0
    fly(fleet, 1.0)
    assert fleet.dropped[1] == "disarmed"
    where = (lost.north, lost.east)
    sent = lost.setpoints_received
    fleet.set_behavior(VEE())                                           # the user carries on with the other two
    fleet.behavior.move_to(60.0, 0.0)
    lost.state.armed = True                                             # somebody arms it, in OFFBOARD
    lost.state.main_mode, lost.state.sub_mode = PX4_MODES["OFFBOARD"]
    fly(fleet, 20.0)
    assert lost.setpoints_received == sent                               # nothing was sent for it to chase
    assert (lost.north, lost.east) == pytest.approx(where, abs=0.2) and lost.alt == pytest.approx(0.0, abs=0.2)


def test_the_swarm_carries_on_with_the_drones_that_are_left():
    fleet, formation = in_formation()
    fleet.links[2].state.main_mode, fleet.links[2].state.sub_mode = PX4_MODES["POSCTL"]   # the pilot took drone 3
    fly(fleet, 1.0)
    fleet.set_behavior(GoHome())
    home = fleet.behavior
    assert fly_until(fleet, home.finished, 60.0)                        # not held up waiting for drone 3
    assert fleet.settled()


def test_when_every_drone_has_dropped_out_nothing_is_flying():
    fleet, _ = in_formation()
    for drone in fleet.links:
        drone.state.armed = False
    fly(fleet, 0.5)
    assert not fleet.flying() and fleet.behavior is None and not fleet.settled()


def test_landing_is_not_mistaken_for_drones_dropping_out():
    fleet, _ = in_formation()
    done = {}
    lander = threading.Thread(target=lambda: done.setdefault("answer", fleet.land(timeout=20.0)))
    lander.start()
    deadline = time.monotonic() + 30.0
    while lander.is_alive() and time.monotonic() < deadline:
        fly(fleet, 0.5)
    lander.join(1.0)
    assert done["answer"] == (True, "All drones landed and disarmed.")
    assert fleet.dropped == {} and not safety_stops(fleet)


def test_a_drone_that_refuses_to_land_is_still_watched():
    fleet, _ = in_formation()
    fleet.links[0].accept_modes = False
    stepping = threading.Event()

    def keep_flying():
        while not stepping.is_set():
            fly(fleet, 0.2)

    flyer = threading.Thread(target=keep_flying)
    flyer.start()
    try:
        ok, message = fleet.land(timeout=1.0)
    finally:
        stepping.set()
        flyer.join()
    assert not ok and "drone 1" in message
    assert fleet.refs[0].streaming and fleet.refs[0].engaged            # still hovering on our setpoints, still watched
    assert not fleet.refs[1].streaming and not fleet.refs[2].streaming


def test_landing_leaves_a_dropped_drone_to_whoever_has_it():
    fleet, _ = in_formation()
    fleet.links[1].state.main_mode, fleet.links[1].state.sub_mode = PX4_MODES["POSCTL"]
    fly(fleet, 0.5)
    done = {}
    lander = threading.Thread(target=lambda: done.setdefault("answer", fleet.land(timeout=20.0)))
    lander.start()
    deadline = time.monotonic() + 30.0
    while lander.is_alive() and time.monotonic() < deadline:
        fly(fleet, 0.5)
    lander.join(1.0)
    ok, message = done["answer"]
    assert not ok and "drone 2" in message and "not under swarm control" in message
    assert fleet.links[1].modes_asked == []                              # we did not send the pilot's drone to LAND
    assert not fleet.links[0].state.armed and not fleet.links[2].state.armed


# ---- turning a formation ---------------------------------------------------------------------

@pytest.mark.parametrize("shape", ["line", "column", "x", "ring", "vee", "echelon"])
def test_a_level_formation_turns_right_round_without_a_safety_stop(shape):
    """Each drone used to fly a straight line to its new slot; on a half turn at one height they met in the middle."""
    fleet, formation = in_formation(shape, 6.0, level_at=12.0)
    before = Flight()
    fly(fleet, 1.0, flight=before)
    formation.turn_to(180.0)
    turning = Flight()
    assert fly_until(fleet, lambda: fleet.settled(horizontal=1.0), 90.0, flight=turning)
    assert not safety_stops(fleet)
    assert turning.closest > before.closest - 1.0                        # the shape stayed rigid: nobody closed in
    assert formation.heading == pytest.approx(180.0, abs=0.1)
    assert all(abs(geo.wrap_180(drone.state.heading - 180.0)) < 5.0 for drone in fleet.links)


def test_a_turning_formation_keeps_every_distance_the_same():
    fleet = airborne_fleet()
    formation = Formation("line", 8.0, 0.0)
    formation.start(fleet)

    def gaps():
        t = formation.targets(fleet, 0.05)
        return [geo.distance(t[i].north, t[i].east, t[j].north, t[j].east) for i in range(3) for j in range(i + 1, 3)]

    start = gaps()
    formation.turn_to(270.0)
    rates = []
    for _ in range(2000):
        heading = formation.heading
        assert gaps() == pytest.approx(start)
        rates.append(abs(geo.wrap_180(formation.heading - heading)) / 0.05)
        if formation.at_rest():
            break
    assert formation.at_rest() and formation.heading == pytest.approx(270.0, abs=0.1)
    assert max(rates) <= 30.0 + 1e-6                                     # never faster than its turn-rate limit
    assert rates[0] < 1.0 and rates[-2] < 2.0                            # eases in and eases out


def test_a_formation_turns_the_shorter_way():
    fleet = airborne_fleet()
    formation = Formation("line", 6.0, 350.0)
    formation.start(fleet)
    formation.turn_to(20.0)                                              # 30 degrees clockwise, not 330 the other way
    seen = []
    for _ in range(600):
        formation.targets(fleet, 0.05)
        seen.append(formation.heading)
    assert formation.at_rest()
    assert all(h >= 349.9 or h <= 20.1 for h in seen)


# ---- leaving one height -----------------------------------------------------------------------------

@pytest.mark.parametrize("shape", ["line", "column", "x", "ring"])
def test_a_new_behaviour_from_one_height_waits_until_the_drones_are_apart(shape):
    """Heights and the new behaviour used to change in the same instant, so paths crossed half-separated."""
    fleet, _ = in_formation(shape, 4.0, level_at=12.0)
    spots = [(drone.north, drone.east) for drone in fleet.links]
    moved_while_close = []

    def watch(_):
        heights = sorted(drone.alt for drone in fleet.links)
        if min(b - a for a, b in zip(heights, heights[1:])) < 1.5:
            moved_while_close.append(max(
                math.hypot(drone.north - spots[i][0], drone.east - spots[i][1]) for i, drone in enumerate(fleet.links)
            ))

    fleet.set_behavior(Formation(shape, 4.0, 180.0))                     # the same shape, back to front: every path crosses
    assert "separate heights" in fleet.activity()
    assert not fleet.settled()
    flight = fly(fleet, 60.0, each=watch)
    assert not safety_stops(fleet)
    assert moved_while_close and max(moved_while_close) < 0.5            # nobody set off until they were apart
    assert flight.closest_on_one_level > 3.0
    assert fleet.settled(horizontal=1.0)


def test_a_command_given_while_separating_is_not_lost():
    fleet, _ = in_formation("line", 4.0, level_at=12.0)
    fleet.go_to(40.0, 0.0)                                               # in a formation, so the formation is moved
    fly(fleet, 1.0)
    assert fly_until(fleet, lambda: fleet.settled(horizontal=1.0), 90.0)
    assert fleet.center()[0] == pytest.approx(40.0, abs=1.0)


def test_a_second_command_while_separating_does_not_start_early():
    """The second pass of the review: the heights asked for are not the heights the drones are at."""
    fleet, _ = in_formation("line", 4.0, level_at=12.0)
    spots = [(drone.north, drone.east) for drone in fleet.links]
    fleet.set_behavior(Formation("line", 4.0, 180.0))        # starts separating ...
    fly(fleet, 0.3)
    fleet.set_behavior(Formation("column", 4.0, 90.0))       # ... and is replaced before they are apart
    assert fleet._separating is not None
    moved_while_close = []

    def watch(_):
        heights = sorted(drone.alt for drone in fleet.links)
        if min(b - a for a, b in zip(heights, heights[1:])) < 1.5:
            moved_while_close.append(max(
                math.hypot(drone.north - spots[i][0], drone.east - spots[i][1]) for i, drone in enumerate(fleet.links)
            ))

    fly(fleet, 60.0, each=watch)
    assert not safety_stops(fleet) and max(moved_while_close) < 0.5
    assert fleet.settled(horizontal=1.0) and fleet.behavior.shape == "column"


def test_a_command_right_after_asking_for_separate_heights_still_waits_for_them():
    fleet, _ = in_formation("line", 4.0, level_at=12.0)
    fleet.set_altitudes([10.0, 14.0, 18.0])                  # separate heights asked for, not yet reached
    fleet.set_behavior(Formation("line", 4.0, 180.0))
    assert fleet._separating is not None and fleet.altitudes == [10.0, 14.0, 18.0]
    flight = fly(fleet, 60.0)
    assert not safety_stops(fleet) and flight.closest_on_one_level > 3.0
    assert fleet.settled(horizontal=1.0)


def test_a_command_during_the_climb_after_takeoff_waits_for_the_layers():
    fleet = airborne_fleet()
    for drone in fleet.links:                                 # all three still low, just off the ground
        drone.alt = 2.0
        drone.report()
    fleet.set_behavior(VEE())
    assert fleet._separating is not None
    assert fly_until(fleet, lambda: fleet._separating is None, 30.0)
    assert [drone.alt for drone in fleet.links] == pytest.approx([10.0, 13.0, 16.0], abs=0.75)


def test_separating_ends_on_real_gaps_not_on_being_near_a_layer():
    fleet, _ = in_formation("line", 4.0, level_at=12.0)
    fleet.set_altitudes([11.0, 13.0, 15.0])                  # layers only 2 m apart
    fleet.set_behavior(Formation("line", 4.0, 180.0))
    gaps_when_released = []

    def watch(_):
        if fleet._separating is None and not gaps_when_released:
            heights = sorted(drone.alt for drone in fleet.links)
            gaps_when_released.append(min(b - a for a, b in zip(heights, heights[1:])))

    fly(fleet, 60.0, each=watch)
    assert gaps_when_released and gaps_when_released[0] > 1.5
    assert not safety_stops(fleet) and fleet.settled(horizontal=1.0)


def test_holding_does_not_separate_a_level_formation():
    fleet, _ = in_formation("line", 4.0, level_at=12.0)
    fleet.set_behavior(Hold())
    assert fleet.altitudes == [12.0, 12.0, 12.0] and fleet._separating is None


def test_layers_closer_than_the_safe_gap_count_as_one_height():
    """10 / 11.2 / 13 m used to count as "separate" (over 1 m) while sitting inside the 1.5 m conflict band."""
    fleet = airborne_fleet(altitudes=(10.0, 11.2, 13.0))
    fleet.set_behavior(VEE())
    assert fleet._separating is not None
    gaps = sorted(fleet.altitudes)
    assert min(b - a for a, b in zip(gaps, gaps[1:])) >= 2.0


# ---- joining an orbit ------------------------------------------------------------------------------------

@pytest.mark.parametrize("starts", [((-40.0, 0.0), (-40.0, 3.0), (-40.0, 6.0)), ((0.0, 0.0), (0.0, 3.0), (0.0, 6.0))])
def test_drones_join_an_orbit_round_the_outside_not_across_it(starts):
    """Drones 2 and 3 used to fly straight to start points a third of the way round: through the circle."""
    fleet = airborne_fleet(starts)
    centre, radius = (40.0, 3.0), 25.0
    orbit = Orbit(centre, radius, speed=2.5, laps=0.25)
    fleet.set_behavior(orbit)
    nearest = [math.inf] * 3

    def watch(_):
        for i, drone in enumerate(fleet.links):
            nearest[i] = min(nearest[i], geo.distance(drone.north, drone.east, *centre))

    flown = 0.0
    while orbit.phase == "joining" and flown < 200.0:
        fly(fleet, 1.0, each=watch)
        flown += 1.0
    assert orbit.phase == "orbiting"
    assert min(nearest) > radius - 2.5                                   # nobody cut inside the circle
    assert not safety_stops(fleet)
    assert fly_until(fleet, orbit.finished, 120.0)
    bearings = sorted(geo.bearing_deg(*centre, d.north, d.east) for d in fleet.links)
    assert (bearings[1] - bearings[0]) == pytest.approx(120.0, abs=8.0)


def test_an_orbit_does_not_wait_for_a_drone_that_dropped_out():
    fleet = airborne_fleet()
    fleet.links[2].state.main_mode, fleet.links[2].state.sub_mode = PX4_MODES["RTL"]
    fly(fleet, 0.5)
    orbit = Orbit((40.0, 3.0), 20.0, laps=0.0)
    fleet.set_behavior(orbit)
    assert fly_until(fleet, lambda: orbit.phase == "orbiting", 150.0)


# ---- takeoff ---------------------------------------------------------------------------------------------------

class Ticker:
    """Runs the control tick and the pretend drones in the background, for calls that block (takeoff, land)."""

    def __init__(self, fleet):
        self.fleet = fleet
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            fly(self.fleet, 0.05)
            time.sleep(0.01)                 # five times faster than real time

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()


def test_takeoff_then_everything_is_watched():
    fleet = grounded_fleet()
    with Ticker(fleet):
        ok, message = fleet.takeoff([4.0, 6.0, 8.0])
    assert ok, message
    assert all(ref.engaged and ref.streaming for ref in fleet.refs)
    assert [drone.alt for drone in fleet.links] == pytest.approx([4.0, 6.0, 8.0], abs=0.75)


def test_a_drone_disarming_during_the_climb_stops_the_takeoff():
    fleet = grounded_fleet()

    def disarm_soon():
        while not all(ref.engaged for ref in fleet.refs):
            time.sleep(0.02)
        fleet.links[1].state.armed = False

    threading.Thread(target=disarm_soon, daemon=True).start()
    with Ticker(fleet):
        ok, message = fleet.takeoff([4.0, 6.0, 8.0])
    assert not ok and "drone 2 disarmed" in message
    assert not fleet.flying()
    assert fleet.links[0].modes_asked[-1] == "LAND" and fleet.links[2].modes_asked[-1] == "LAND"


def test_no_takeoff_on_a_low_battery_or_with_a_drone_already_armed():
    fleet = grounded_fleet()
    fleet.links[2].state.battery_pct = 12
    ok, message = fleet.takeoff([4.0, 6.0, 8.0])
    assert not ok and "drone 3 (12%)" in message and not fleet.flying()
    fleet.links[2].state.battery_pct = -1                                 # not reported: PX4's own checks decide
    fleet.links[0].state.armed = True
    ok, message = fleet.takeoff([4.0, 6.0, 8.0])
    assert not ok and "drone 1 already armed" in message and not fleet.flying()


def test_a_takeoff_that_runs_out_of_time_says_the_drones_are_in_the_air():
    """It used to answer "Takeoff failed" and leave them hovering with nobody told."""
    fleet = grounded_fleet()
    with Ticker(fleet):
        ok, message = fleet.takeoff([40.0, 43.0, 46.0], timeout=2.0)
    assert not ok and "AIRBORNE" in message
    assert fleet.flying() and isinstance(fleet.behavior, Hold)


def test_a_low_battery_in_flight_is_said_once():
    fleet, _ = in_formation()
    fleet.links[0].state.battery_pct = 22
    fly(fleet, 2.0)
    assert sum("LOW BATTERY: drone 1" in event for event in fleet.events) == 1


def test_takeoff_points_at_different_heights_are_pointed_out():
    fleet = grounded_fleet()
    for drone, sea_level in zip(fleet.links, (488.0, 488.2, 491.5)):
        drone.state.amsl_alt = sea_level
    fleet._check_level_ground()
    assert any("differ in height by about 3.5 m" in event for event in fleet.events)


# ---- separation ----------------------------------------------------------------------------------------------------

def test_height_above_sea_level_is_believed_when_it_says_two_drones_are_level():
    """Layers are measured from each drone's own takeoff point; on a slope 3 m of "layer" can be 0 m of air."""
    fleet = airborne_fleet(starts=((0.0, 0.0), (0.0, 1.5), (0.0, 40.0)))
    assert fleet._conflict() is None                                      # 3 m apart by their own measure
    fleet.links[0].state.amsl_alt = 500.0                                 # but the same height above the sea
    fleet.links[1].state.amsl_alt = 500.2
    conflict = fleet._conflict()
    assert conflict is not None and conflict[:2] == (0, 1)


def test_the_speed_limit_holds_even_when_chasing_a_fast_target():
    from dimos_swarm.behaviors import Target
    from dimos_swarm.fleet import Reference

    fleet = airborne_fleet(max_speed=4.0)
    ref = Reference()
    fastest = 0.0
    for step in range(400):
        target = Target(50.0 + 6.0 * step * 0.05, 0.0, 10.0, None, 6.0, 0.0)   # 50 m ahead and doing 6 m/s
        fleet._advance_reference(ref, target, 0.05)
        fastest = max(fastest, math.hypot(ref.vel_north, ref.vel_east))
    assert fastest == pytest.approx(4.0) and fastest <= 4.0 + 1e-9


# ---- plans ---------------------------------------------------------------------------------------------------------------

def test_a_cancelled_climb_says_that_the_circle_was_not_started():
    """A height command during the climb used to cancel the orbit silently."""
    fleet = airborne_fleet()
    fleet.rate_hz = 200.0
    fleet.climb_then([30.0, 33.0, 36.0], Orbit((40.0, 0.0), 20.0))
    time.sleep(0.05)
    fleet.set_altitudes([20.0, 23.0, 26.0])
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not any("was not started" in e for e in fleet.events):
        time.sleep(0.05)
    assert any("Cancelled by a newer command" in e and "orbit was not started" in e for e in fleet.events)
    assert not isinstance(fleet.behavior, Orbit)


def test_landing_ends_a_plan_that_is_still_waiting():
    fleet = airborne_fleet()
    serial = fleet._plan_serial
    fleet.refs[0].streaming = fleet.refs[1].streaming = fleet.refs[2].streaming = False
    for drone in fleet.links:
        drone.state.armed = False
    fleet.land(timeout=0.5)
    assert fleet._plan_serial > serial
