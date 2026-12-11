"""Regression tests for three bugs found in a review: a failing behaviour, big formation turns, and shared command ids."""
import itertools
import math
import threading
import time

import pytest
from pymavlink import mavutil

from dimos_swarm import Fleet, geo
from dimos_swarm.behaviors import Formation
from dimos_swarm.behaviors.base import Behavior, Target
from dimos_swarm.behaviors.formation import shape_slots
from dimos_swarm.px4_link import Px4Link

ORIGIN = (47.397742, 8.545594)


def _fleet_in_the_air(altitudes):
    fleet = Fleet()
    fleet.origin = ORIGIN
    fleet.altitudes = list(altitudes)
    for i, link in enumerate(fleet.links):
        link.poll = lambda: None
    return fleet


def _track(fleet):
    """Perfect tracking: every drone is exactly where its reference is."""
    for i, ref in enumerate(fleet.refs):
        s = fleet.links[i].state
        s.lat, s.lon = geo.to_lat_lon(ref.north, ref.east, *ORIGIN)
        s.rel_alt, s.vel_north, s.vel_east = ref.alt, ref.vel_north, ref.vel_east
        s.armed, s.last_position_time = True, time.monotonic()


# ---- 1. a behaviour that raises must not silence the drones or the safety check -------------------

class _Raises(Behavior):
    name = "raises"

    def targets(self, fleet, dt):
        raise ZeroDivisionError("bug in a behaviour")


def test_a_failing_behaviour_turns_into_a_safety_hold_and_setpoints_keep_flowing():
    fleet = _fleet_in_the_air([10.0, 13.0, 16.0])
    sent = [0, 0, 0]
    for i, link in enumerate(fleet.links):
        link.send_setpoint = lambda *a, i=i, **k: sent.__setitem__(i, sent[i] + 1)
        fleet.refs[i].north, fleet.refs[i].east, fleet.refs[i].alt, fleet.refs[i].streaming = 0.0, 3.0 * i, 10.0 + 3 * i, True
    _track(fleet)
    fleet.behavior = _Raises()
    for _ in range(40):
        _track(fleet)
        fleet._tick(0.05)
    assert fleet.behavior.name == "hold (behaviour error)"
    assert sent == [40, 40, 40]                        # not one tick without setpoints
    errors = [e for e in fleet.events if "BEHAVIOUR ERROR" in e]
    assert len(errors) == 1                            # said once, not twenty times a second


def test_the_safety_stop_still_works_after_a_behaviour_failed():
    fleet = _fleet_in_the_air([10.0, 10.0, 10.0])      # one layer, so closeness matters
    for i, ref in enumerate(fleet.refs):
        ref.north, ref.east, ref.alt, ref.streaming = 0.0, 1.0 * i, 10.0, True   # 1 m apart: too close
    _track(fleet)
    fleet.behavior = _Raises()
    fleet._tick(0.05)
    assert fleet.behavior.name == "hold (behaviour error)"
    assert any("BEHAVIOUR ERROR" in e for e in fleet.events)


# ---- 2. turning a formation swings it round its centre instead of cutting across it ---------------

@pytest.mark.parametrize("shape", ["line", "ring", "vee", "column"])
@pytest.mark.parametrize("turn", [90.0, 120.0, 180.0])
def test_turning_a_level_formation_never_brings_two_drones_close(shape, turn):
    fleet = _fleet_in_the_air([20.0, 20.0, 20.0])
    for i, (fwd, right) in enumerate(shape_slots(shape, 3, 6.0)):
        ref = fleet.refs[i]
        ref.north, ref.east, ref.alt, ref.streaming = fwd, right, 20.0, True
    fleet._apply_behavior(Formation(shape, 6.0, 0.0))
    fleet.behavior.turn_to(turn)
    closest = 99.0
    for _ in range(int(25 / 0.05)):
        _track(fleet)
        fleet._tick(0.05)
        closest = min(closest, min(
            math.hypot(fleet.refs[a].north - fleet.refs[b].north, fleet.refs[a].east - fleet.refs[b].east)
            for a, b in itertools.combinations(range(3), 2)
        ))
    assert not any("SAFETY STOP" in e for e in fleet.events)
    assert closest > 3.5                               # a rigid 6 m shape keeps its spacing (3.5+ with tracking lag)
    assert fleet.behavior.at_rest()                    # and the turn finished


def test_a_formation_is_not_at_rest_until_its_turn_is_done(three_on_a_line):
    formation = Formation("line", 6.0, heading=0.0)
    formation.start(three_on_a_line)
    formation.turn_to(180.0)
    formation.targets(three_on_a_line, 0.05)
    assert not formation.at_rest()
    for _ in range(int(20 / 0.05)):
        formation.targets(three_on_a_line, 0.05)
    assert formation.at_rest()


# ---- 3. two callers asking for the same MAVLink command must each get their own answer -----------

class _FakeMav:
    """Stands in for PX4: accepts every command 0.3 s after it arrives."""

    def __init__(self):
        self.mav = self
        self.due = []

    def recv_match(self, blocking=False):
        for item in list(self.due):
            if time.monotonic() >= item[0]:
                self.due.remove(item)
                return _Ack(item[1])
        return None

    def command_long_send(self, sysid, comp, command, confirmation, *params):
        self.due.append((time.monotonic() + 0.3, command))

    def heartbeat_send(self, *args):
        pass


class _Ack:
    def __init__(self, command):
        self.command, self.result = command, mavutil.mavlink.MAV_RESULT_ACCEPTED

    def get_srcSystem(self):
        return 1

    def get_type(self):
        return "COMMAND_ACK"


def test_two_simultaneous_identical_commands_are_both_answered():
    link = Px4Link(0, "udpin:0.0.0.0:1")
    link.target_system = 1
    link._mav = _FakeMav()
    stop = threading.Event()

    def pump():
        while not stop.is_set():
            link.poll()
            time.sleep(0.01)

    threading.Thread(target=pump, daemon=True).start()
    results = {}

    def ask(name, delay):
        time.sleep(delay)
        results[name] = link.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 4, 6, timeout=1.5)

    threads = [threading.Thread(target=ask, args=("A", 0.0)), threading.Thread(target=ask, args=("B", 0.1))]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    stop.set()
    assert results["A"] == (True, "accepted")
    assert results["B"] == (True, "accepted")
    assert link._waiting == {}                         # nothing left behind


def test_a_command_that_times_out_forgets_only_itself():
    link = Px4Link(0, "udpin:0.0.0.0:1")
    link.target_system = 1
    link._mav = _FakeMav()
    link._mav.command_long_send = lambda *a, **k: None   # PX4 never answers
    stop = threading.Event()

    def pump():
        while not stop.is_set():
            link.poll()
            time.sleep(0.01)

    threading.Thread(target=pump, daemon=True).start()
    assert link.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 4, 6, timeout=0.2) == (False, "no answer from PX4")
    stop.set()
    assert link._waiting == {}
