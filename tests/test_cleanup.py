"""Regression tests for the clean-up pass: things that were wrong or only half wired.

No simulator, no drones. Needs DimOS for the module tests (skipped where it is not installed).
"""
import json
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("dimos", reason="DimOS is not installed in this Python")

from dimos_swarm import places
from dimos_swarm.modules import fleet_module as fm
from dimos_swarm.modules.simulator_module import SimulatorModule


# ---- the agent can call the simulator questions (a plain RPC is invisible to it) -------------------

@pytest.mark.parametrize("name", ["simulator_status", "simulator_world"])
def test_the_simulator_questions_are_skills_the_agent_can_call(name):
    assert getattr(getattr(SimulatorModule, name), "__skill__", False) is True


# ---- return home: a command given during the pause before landing must win ----------------------------

class _ArrivedHome:
    name = "go home"

    def finished(self):
        return True


def _home_module(monkeypatch, on_pause):
    """A fleet module whose GoHome is already finished; `on_pause` runs when it waits the 2 s before landing."""
    module = object.__new__(fm.SwarmFleetModule)
    landed = []
    module.fleet = SimpleNamespace(
        flying=lambda: True, behavior=None, status_text=lambda: "status", land=lambda: landed.append(True),
    )
    module.fleet.set_behavior = lambda behavior: setattr(module.fleet, "behavior", behavior)
    module._connect_thread = None
    module._connect_message = ""
    module._not_ready = lambda: None
    monkeypatch.setattr(fm, "GoHome", _ArrivedHome)

    real_sleep = time.sleep

    def fake_sleep(seconds):
        if seconds == 2.0:
            on_pause(module)
        else:
            real_sleep(min(seconds, 0.01))

    monkeypatch.setattr(fm, "time", SimpleNamespace(monotonic=time.monotonic, sleep=fake_sleep))
    return module, landed


def test_the_drones_land_after_returning_home_when_nothing_else_is_asked(monkeypatch):
    module, landed = _home_module(monkeypatch, on_pause=lambda m: None)
    module.swarm_return_home()
    module._home_thread.join(timeout=5)
    assert landed == [True]


def test_a_command_given_just_as_the_drones_arrive_home_cancels_the_landing(monkeypatch):
    module, landed = _home_module(monkeypatch, on_pause=lambda m: setattr(m.fleet, "behavior", "something else"))
    module.swarm_return_home()
    module._home_thread.join(timeout=5)
    assert landed == []


# ---- the tallest point told to the module while it is connecting is never lost -------------------------

def test_a_tallest_point_given_before_the_connection_is_applied_once_connected(monkeypatch):
    class Connected:
        floor_m = 0.0

        def __init__(self, *args, **kwargs):
            pass

        def connect(self):
            return True, "ok"

        def close(self):
            pass

    monkeypatch.setattr(fm, "Fleet", Connected)
    module = object.__new__(fm.SwarmFleetModule)
    module.fleet = None
    module._tallest = 40.0
    module._connect_message = ""
    module.config = SimpleNamespace(connections=[], count=3, base_port=14540, max_speed=4.0, connect_wait_s=0.0)
    module._connect()
    assert module.fleet is not None and module.fleet.floor_m == 40.0 + fm.CLEARANCE_M


# ---- OpenStreetMap heights: a floors count is turned into a height, and a bad tag is ignored ---------------

def _reverse(extratags):
    body = {"category": "building", "extratags": extratags, "geojson": {}}
    return lambda request: json.dumps(body).encode()


def test_the_height_tag_is_used_when_there_is_one():
    info = places.building_at(37.0, -122.0, _reverse({"height": "45 m", "building:levels": "3"}))
    assert info["height_m"] == pytest.approx(45.0) and "height tag" in info["height_source"]


def test_floors_are_turned_into_a_height_when_there_is_no_height_tag():
    info = places.building_at(37.0, -122.0, _reverse({"building:levels": "10"}))
    assert info["height_m"] == pytest.approx(10 * 3.2) and "10 floors" in info["height_source"]


def test_an_unreadable_height_tag_falls_back_to_the_floors():
    info = places.building_at(37.0, -122.0, _reverse({"height": "tall", "building:levels": "5"}))
    assert info["height_m"] == pytest.approx(5 * 3.2)


# ---- swarm_goto_gps: a refusal from the fleet must reach the agent as a refusal ----------------------------

def _gps_module(answer):
    from dimos_swarm.messages import SwarmState
    from dimos_swarm.modules.gps_module import GpsNavigationModule

    module = object.__new__(GpsNavigationModule)
    module._state = SwarmState(
        stamp=time.time() + 1000, connected=True, flying=True, settled=True, behavior="hold",
        origin=(47.0, 8.0), center=(47.0, 8.0), text="status text",
    )
    module._state_messages = 1
    module._fleet = SimpleNamespace(fleet_go_to=lambda north, east, speed: answer)
    return module


def test_a_refusal_to_fly_to_a_coordinate_is_passed_back_as_it_is():
    answer = "Refused: that is 5000 m from the takeoff area and the limit is 1000 m."
    started = time.monotonic()
    assert _gps_module(answer).swarm_goto_gps(47.001, 8.001) == answer
    assert time.monotonic() - started < 1.0        # no waiting for drones that were never sent anywhere


def test_a_coordinate_trip_that_is_accepted_still_names_the_target():
    result = _gps_module("Sending the 'vee' formation 20 m at 2.5 m/s, about 8 s.").swarm_goto_gps(47.0001, 8.0001)
    assert result.startswith("Target 47.0001000, 8.0001000. Sending the 'vee' formation")
