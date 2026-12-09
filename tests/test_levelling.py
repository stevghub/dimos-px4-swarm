"""Stacked and level formations, orbit-and-change-height, and orbit with no end.

No simulator: the fleet is built but never connected, and where a test needs the drones to be somewhere
their position is supplied directly.
"""
import time
from types import SimpleNamespace

import pytest

from dimos_swarm import Fleet, altitude_layers
from dimos_swarm.behaviors import Formation, Hold, Orbit


def make_fleet(altitudes=(10.0, 13.0, 16.0)):
    fleet = Fleet([f"udpin:0.0.0.0:{20000 + i}" for i in range(3)], rate_hz=50.0)
    fleet.origin = (0.0, 0.0)
    fleet.altitudes = list(altitudes)
    for ref in fleet.refs:
        ref.streaming = True
    # Drones sit at their layer heights and at distinct places, as if they had arrived.
    fleet.position = lambda i: (float(i) * 10.0, 0.0, fleet.altitudes[i])  # type: ignore[method-assign]
    return fleet


def wait_for(check, seconds=5.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.02)
    return False


# ---- the layers themselves ---------------------------------------------------------------

def test_one_height_is_noticed_and_separate_heights_are_not():
    assert altitude_layers.shares_height([20.0, 20.0, 20.0])
    assert altitude_layers.shares_height([20.0, 20.5, 25.0])
    assert not altitude_layers.shares_height([10.0, 13.0, 16.0])


def test_spreading_keeps_the_average_and_the_order():
    layers = altitude_layers.spread([20.0, 20.0, 20.0])
    assert layers == [17.0, 20.0, 23.0]
    out = altitude_layers.spread([22.0, 20.0, 21.0])       # drone 2 is the lowest, so it stays the lowest
    assert sorted(range(3), key=lambda i: out[i]) == [1, 2, 0]
    assert sum(out) / 3 == pytest.approx(21.0)


def test_spreading_never_goes_below_the_minimum_height():
    layers = altitude_layers.spread([3.0, 3.0, 3.0])
    assert min(layers) >= altitude_layers.MIN_ALTITUDE_M


# ---- orbit that does not end -------------------------------------------------------------

def test_an_orbit_of_zero_laps_never_finishes():
    fleet = make_fleet()
    orbit = Orbit((0.0, 0.0), radius=10.0, speed=2.5, laps=0.0)
    orbit.start(fleet)
    orbit.phase = "orbiting"
    for _ in range(4000):          # 80 s at 50 Hz: far more than one lap
        orbit.targets(fleet, 0.02)
    assert orbit.phase == "orbiting" and not orbit.finished() and not orbit.at_rest()
    assert orbit.laps_done() > 1.0
    assert "until told to stop" in orbit.describe()


def test_negative_laps_are_refused():
    with pytest.raises(ValueError):
        Orbit((0.0, 0.0), radius=10.0, laps=-1.0)


def test_changing_height_does_not_change_the_orbit():
    fleet = make_fleet()
    orbit = Orbit((0.0, 0.0), radius=10.0, laps=0.0)
    orbit.start(fleet)
    orbit.phase = "orbiting"
    before = orbit.targets(fleet, 0.02)
    fleet.altitudes = [20.0, 20.0, 20.0]
    after = orbit.targets(fleet, 0.02)
    assert [t.alt for t in after] == [20.0, 20.0, 20.0]
    assert orbit.phase == "orbiting"
    assert abs(after[0].north - before[0].north) < 0.2        # same circle, a hair further round


# ---- when one height is allowed ------------------------------------------------------------

def test_one_height_is_allowed_while_orbiting_but_not_while_joining():
    fleet = make_fleet()
    orbit = Orbit((0.0, 0.0), radius=10.0, laps=0.0)
    fleet.set_behavior(orbit)
    orbit.phase = "joining"
    assert "still flying to the circle" in fleet.level_blocker([20.0, 20.0, 20.0])
    orbit.phase = "orbiting"
    assert fleet.level_blocker([20.0, 20.0, 20.0]) is None


def test_one_height_is_not_allowed_while_following_or_in_a_formation_that_is_still_moving():
    fleet = make_fleet()
    fleet.set_behavior(Formation("vee", 6.0))
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    assert "still moving into place" in fleet.level_blocker([20.0, 20.0, 20.0])
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    assert fleet.level_blocker([20.0, 20.0, 20.0]) is None
    assert fleet.level_blocker([10.0, 13.0, 16.0]) is None     # separate heights are always fine


def test_a_safety_stop_hold_does_not_allow_one_height():
    fleet = make_fleet()
    stop = Hold(use_actual_position=True)
    stop.safety = True                                         # type: ignore[attr-defined]
    fleet.set_behavior(stop)
    assert fleet.level_blocker([20.0, 20.0, 20.0]) is not None


# ---- building a level formation ----------------------------------------------------------

def test_a_stacked_formation_starts_at_once_and_keeps_the_heights():
    fleet = make_fleet()
    assert fleet.form(Formation("vee", 6.0), level=False) == "stacked"
    assert isinstance(fleet.behavior, Formation)
    assert fleet.altitudes == [10.0, 13.0, 16.0]


def test_a_level_formation_arrives_at_separate_heights_and_then_comes_to_one():
    fleet = make_fleet()
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    assert fleet.form(Formation("line", 8.0), level=True) == "level"
    assert wait_for(lambda: fleet.altitudes == [13.0, 13.0, 13.0])      # the group's average height
    assert isinstance(fleet.behavior, Formation) and fleet.behavior.shape == "line"


def test_the_height_for_a_level_formation_can_be_chosen():
    fleet = make_fleet()
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    fleet.form(Formation("line", 8.0), level=True, altitude=25.0)
    assert wait_for(lambda: fleet.altitudes == [25.0, 25.0, 25.0])


def test_the_heights_stay_separate_until_everyone_has_arrived():
    fleet = make_fleet()
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    fleet.form(Formation("line", 8.0), level=True)
    time.sleep(0.5)
    assert fleet.altitudes == [10.0, 13.0, 16.0]               # not levelled yet
    assert isinstance(fleet.behavior, Formation)               # but already flying to the places


def test_a_new_command_cancels_a_levelling_that_has_not_happened_yet():
    fleet = make_fleet()
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    fleet.form(Formation("line", 8.0), level=True)
    time.sleep(0.3)
    fleet.set_behavior(Hold())                                 # the user says something else
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    time.sleep(0.6)
    assert fleet.altitudes == [10.0, 13.0, 16.0]


def test_changing_the_height_by_hand_cancels_it_too():
    fleet = make_fleet()
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    fleet.form(Formation("line", 8.0), level=True)
    time.sleep(0.3)
    fleet.set_altitudes([30.0, 33.0, 36.0])
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    time.sleep(0.6)
    assert fleet.altitudes == [30.0, 33.0, 36.0]


def test_changing_shape_from_level_first_separates_the_drones():
    fleet = make_fleet(altitudes=(20.0, 20.0, 20.0))
    fleet.form(Formation("vee", 8.0), level=False)
    assert wait_for(lambda: isinstance(fleet.behavior, Formation) and fleet.behavior.shape == "vee")
    assert not altitude_layers.shares_height(fleet.altitudes)  # they were spread before the shape was flown


def test_any_other_behaviour_from_level_separates_the_drones_first():
    fleet = make_fleet(altitudes=(20.0, 20.0, 20.0))
    fleet.set_behavior(Orbit((0.0, 0.0), radius=10.0))
    assert not altitude_layers.shares_height(fleet.altitudes)
    assert "separate heights" in fleet.events[-1]


def test_climb_then_orbit_starts_the_circle_only_after_the_climb():
    fleet = make_fleet()
    state = {"at_layers": False}
    fleet._at_layers = lambda: state["at_layers"]              # type: ignore[method-assign]
    orbit = Orbit((0.0, 0.0), radius=10.0)
    fleet.climb_then([50.0, 53.0, 56.0], orbit)
    time.sleep(0.4)
    assert fleet.altitudes == [50.0, 53.0, 56.0] and fleet.behavior is None
    state["at_layers"] = True
    assert wait_for(lambda: fleet.behavior is orbit)


# ---- the skills ----------------------------------------------------------------------------

dimos = pytest.importorskip("dimos", reason="DimOS is not installed in this Python")
from dimos_swarm.modules import SwarmFleetModule  # noqa: E402


def fleet_module(count=3):
    module = object.__new__(SwarmFleetModule)
    module.fleet = SimpleNamespace(flying=lambda: True, count=count, calls=[])
    module.fleet.form = lambda formation, level, altitude=None: module.fleet.calls.append((formation.shape, level, altitude))
    module._connect_thread = None
    module._connect_message = ""
    return module


def test_a_formation_without_horizontal_or_vertical_is_turned_back_with_the_question():
    module = fleet_module()
    answer = module.fleet_formation("vee", 6.0, 0.0, "", 0.0)
    assert answer.startswith("Refused:") and "horizontal or vertical" in answer
    assert module.fleet.calls == []


def test_vertical_and_horizontal_are_accepted_and_so_are_the_older_words():
    module = fleet_module()
    assert "vertical" in module.fleet_formation("vee", 6.0, 0.0, "Vertical", 0.0)
    assert "horizontal" in module.fleet_formation("line", 8.0, 90.0, "horizontal", 0.0)
    module.fleet_formation("column", 8.0, 0.0, "stacked", 0.0)
    module.fleet_formation("ring", 8.0, 0.0, "level", 0.0)
    assert module.fleet.calls == [("vee", False, None), ("line", True, None), ("column", False, None), ("ring", True, None)]


def test_a_level_formation_needs_room_between_the_drones():
    module = fleet_module()
    answer = module.fleet_formation("line", 3.0, 0.0, "horizontal", 0.0)
    assert answer.startswith("Refused:") and "4 m" in answer
    assert module.fleet.calls == []


def test_a_level_formation_height_must_be_a_usable_one():
    module = fleet_module()
    assert module.fleet_formation("line", 8.0, 0.0, "horizontal", 500.0).startswith("Refused:")


def test_setting_one_height_during_an_orbit_says_when_it_is_safe():
    module = fleet_module()
    orbit = Orbit((0.0, 0.0), radius=10.0, laps=0.0)
    fleet = make_fleet()
    fleet.set_behavior(orbit)
    orbit.phase = "orbiting"
    module.fleet = fleet
    fleet.flying = lambda: True                                # type: ignore[method-assign]
    answer = module.fleet_set_altitudes([20.0, 20.0, 20.0])
    assert answer.startswith("Altitude layers set to 20 m, 20 m, 20 m.") and "share one height" in answer
    assert fleet.altitudes == [20.0, 20.0, 20.0]


# ---- simulation: the user says how tall the tallest thing around is ----------------------------

def sim_module(simulation=True, tallest=None, count=3):
    module = fleet_module(count)
    module.config = SimpleNamespace(simulation=simulation, max_range=1000.0)
    module._tallest = tallest
    module.fleet.altitudes = [10.0, 13.0, 16.0]
    module.fleet.floor_m = 0.0
    module.fleet.max_speed = 4.0
    module.fleet.climb_then = lambda layers, behavior: None
    module.fleet.takeoffs = []
    module._not_ready = lambda: None
    module.fleet.takeoff = lambda layers: module.fleet.takeoffs.append(layers) or (True, "All drones at altitude.")
    module.fleet.status_text = lambda: "status"
    return module


def test_in_a_simulation_takeoff_asks_for_the_tallest_point_first():
    module = sim_module()
    answer = module.swarm_takeoff(10.0, 3.0)
    assert answer.startswith("Refused:") and "tallest point" in answer and "swarm_set_tallest_point" in answer
    assert module.fleet.takeoffs == []


def test_takeoff_goes_ahead_once_the_tallest_point_is_known_and_low_enough_to_clear():
    module = sim_module()
    assert "recorded" in module.swarm_set_tallest_point(0.0)
    assert module.fleet.floor_m == 5.0
    assert module.swarm_takeoff(10.0, 3.0).startswith("Airborne")
    assert module.fleet.takeoffs == [[10.0, 13.0, 16.0]]


def test_takeoff_below_five_metres_over_the_tallest_point_is_refused_with_the_height_to_use():
    module = sim_module()
    module.swarm_set_tallest_point(30.0)
    answer = module.swarm_takeoff(10.0, 3.0)
    assert answer.startswith("Refused:") and "35 m" in answer
    assert module.fleet.takeoffs == []
    assert module.swarm_takeoff(35.0, 3.0).startswith("Airborne")


def test_heights_formations_and_orbit_climbs_keep_clear_of_the_tallest_point():
    module = sim_module(tallest=40.0)
    assert module.fleet_set_altitudes([30.0, 33.0, 36.0]).startswith("Refused:")
    assert module.fleet_formation("vee", 6.0, 0.0, "horizontal", 20.0).startswith("Refused:")
    assert module.fleet_orbit(0.0, 50.0, 20.0, 1.0, 2.0, True, climb_first=[41.0, 44.0, 47.0]).startswith("Refused:")
    assert module.fleet.calls == []


def test_not_a_simulation_nothing_is_asked_and_nothing_is_limited_until_a_height_is_given():
    module = sim_module(simulation=False)
    assert module.swarm_takeoff(10.0, 3.0).startswith("Airborne")
    module.swarm_set_tallest_point(25.0)
    assert module.swarm_takeoff(10.0, 3.0).startswith("Refused:")


def test_the_tallest_point_must_be_a_sensible_number():
    module = sim_module()
    assert module.swarm_set_tallest_point(-1.0).startswith("Refused:")
    assert module.swarm_set_tallest_point(5000.0).startswith("Refused:")
    assert module._tallest is None


def test_spreading_heights_never_dips_below_the_floor():
    layers = altitude_layers.spread([40.0, 40.0, 40.0], floor=39.0)
    assert min(layers) >= 39.0 and altitude_layers.check(layers, 3)[0]
    assert altitude_layers.spread([40.0, 40.0, 40.0]) == [37.0, 40.0, 43.0]


# ---- found by review: what the fleet module says ------------------------------------------------

def test_a_drone_that_dropped_out_cannot_be_made_the_leader():
    module = fleet_module()
    module.fleet.dropped = {1: "left OFFBOARD mode (now RTL)"}
    module.fleet.set_behavior = lambda behavior: module.fleet.calls.append(behavior)
    answer = module.fleet_follow(2, 6.0, "column")
    assert answer.startswith("Refused:") and "not under swarm control" in answer
    assert module.fleet.calls == []
    assert "Drone 1 is leading" in module.fleet_follow(1, 6.0, "column")


def test_a_takeoff_that_left_the_drones_airborne_is_not_called_failed():
    module = sim_module(tallest=0.0)
    module.fleet.flying = lambda: True
    module.fleet.takeoff = lambda layers: (False, "Not every drone reached its altitude in time. The drones are AIRBORNE.")
    assert module.swarm_takeoff(10.0, 3.0).startswith("Takeoff incomplete:")
    module.fleet.flying = lambda: False
    module.fleet.takeoff = lambda layers: (False, "drone 1: arming denied.")
    assert module.swarm_takeoff(10.0, 3.0).startswith("Takeoff failed:")


def test_the_tallest_point_travels_with_the_swarm_state():
    from dimos_swarm.messages import SwarmState

    assert SwarmState(stamp=0.0, connected=True, flying=True, settled=True, behavior="hold").tallest is None
    assert SwarmState(stamp=0.0, connected=True, flying=True, settled=True, behavior="hold", tallest=30.0).tallest == 30.0


def test_two_connection_attempts_at_once_make_one_fleet(monkeypatch):
    import threading

    import dimos_swarm.modules.fleet_module as fleet_module_file

    made = []

    class SlowFleet:
        def __init__(self, links, max_speed):
            made.append(self)
            self.floor_m = 0.0

        def connect(self):
            time.sleep(0.3)
            return True, "Connected to 3 drones."

        def status_text(self):
            return "status"

        def close(self):
            pass

    monkeypatch.setattr(fleet_module_file, "Fleet", SlowFleet)
    module = object.__new__(SwarmFleetModule)
    module.fleet = None
    module._connect_thread = None
    module._connect_message = "Not connected yet."
    module._tallest = None
    module.config = SimpleNamespace(connections=[], count=3, base_port=14540, max_speed=4.0)
    answers = []
    callers = [threading.Thread(target=lambda: answers.append(module.swarm_connect())) for _ in range(2)]
    for caller in callers:
        caller.start()
        time.sleep(0.05)
    for caller in callers:
        caller.join()
    assert len(made) == 1
    assert sorted(a.splitlines()[0] for a in answers) == ["Connected to 3 drones.", "Still connecting. Try again in a few seconds."]
