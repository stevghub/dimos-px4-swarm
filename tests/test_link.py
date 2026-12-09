"""The MAVLink link and the fleet's hold on its ports, without a drone."""
import socket
import threading
import time

import pytest
from pymavlink import mavutil

from dimos_swarm import Fleet
from dimos_swarm.fleet import _listen_address, _PortClaim
from dimos_swarm.px4_link import Px4Link

SET_MODE = mavutil.mavlink.MAV_CMD_DO_SET_MODE


class Wire:
    """Stands in for pymavlink: records what is sent and hands back what a test queued."""

    def __init__(self):
        self.sent, self.inbox, self.mav = [], [], self

    def recv_match(self, blocking=False):
        return self.inbox.pop(0) if self.inbox else None

    def command_long_send(self, *args):
        self.sent.append(args)

    def heartbeat_send(self, *args):
        pass


class Ack:
    def __init__(self, command, result=0, system=1):
        self.command, self.result, self._system = command, result, system

    def get_srcSystem(self):
        return self._system

    def get_type(self):
        return "COMMAND_ACK"


class Text:
    def __init__(self, text):
        self.text = text

    def get_srcSystem(self):
        return 1

    def get_type(self):
        return "STATUSTEXT"


def link_on_a_wire():
    link = Px4Link(0, "x")
    link._mav = Wire()
    link.target_system = 1
    return link


def poll_until(link, done, seconds=2.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        link.poll()
        time.sleep(0.005)
    return done()


def test_two_callers_sending_the_same_command_both_get_their_answer():
    """Answers are matched by command number alone, so the second caller used to take the first one's."""
    link = link_on_a_wire()
    answers = {}
    callers = [
        threading.Thread(target=lambda name=name: answers.setdefault(name, link.command(SET_MODE, 1, 4, 6, timeout=2.0)))
        for name in ("first", "second")
    ]
    for caller in callers:
        caller.start()
    assert poll_until(link, lambda: len(link._mav.sent) == 1)
    time.sleep(0.05)
    link.poll()
    assert len(link._mav.sent) == 1                      # the second waits its turn
    link._mav.inbox.append(Ack(SET_MODE))
    assert poll_until(link, lambda: len(link._mav.sent) == 2)
    link._mav.inbox.append(Ack(SET_MODE))
    assert poll_until(link, lambda: len(answers) == 2)
    for caller in callers:
        caller.join()
    assert answers == {"first": (True, "accepted"), "second": (True, "accepted")}


def test_a_command_that_is_never_answered_times_out_and_leaves_the_link_usable():
    link = link_on_a_wire()
    answer = {}
    caller = threading.Thread(target=lambda: answer.setdefault("a", link.command(SET_MODE, 1, 4, 6, timeout=0.2)))
    caller.start()
    assert poll_until(link, lambda: "a" in answer, 2.0)
    caller.join()
    assert answer["a"] == (False, "no answer from PX4") and link._waiting == {}
    caller = threading.Thread(target=lambda: answer.setdefault("b", link.command(SET_MODE, 1, 4, 6, timeout=2.0)))
    caller.start()
    assert poll_until(link, lambda: len(link._mav.sent) == 2)
    link._mav.inbox.append(Ack(SET_MODE))
    assert poll_until(link, lambda: "b" in answer)
    caller.join()
    assert answer["b"] == (True, "accepted")


def test_requests_nobody_waits_on_do_not_take_an_answer_meant_for_a_caller():
    link = link_on_a_wire()
    link.request_message(mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 1.0)
    link.request_home()
    link.poll()
    assert len(link._mav.sent) == 2 and link._waiting == {}


def test_an_old_status_message_is_not_quoted_as_the_reason_for_a_new_refusal():
    link = link_on_a_wire()
    link._mav.inbox.append(Text("Preflight Fail: old news"))
    link.poll()
    assert link.recent_status_text() == "Preflight Fail: old news"
    link.last_status_time -= 60.0                         # a minute ago
    assert link.recent_status_text() == ""


# ---- one program per drone ---------------------------------------------------------------------

def free_port():
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    return port


def test_a_link_address_is_read_from_its_connection_string():
    assert _listen_address("udpin:0.0.0.0:14540") == ("0.0.0.0", 14540)
    assert _listen_address("udp:127.0.0.1:14541") == ("127.0.0.1", 14541)
    assert _listen_address("udpout:10.0.0.2:14540") is None       # we do not listen there
    assert _listen_address("/dev/ttyUSB0,57600") is None


def test_a_port_another_program_is_listening_on_is_refused():
    """pymavlink opens its ports so that a second program can open them too, without any error."""
    port = free_port()
    other = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}")   # somebody else, already on the drone's port
    try:
        with pytest.raises(RuntimeError, match="already in use"):
            _PortClaim("127.0.0.1", port)
        fleet = Fleet([f"udpin:127.0.0.1:{port}"])
        ok, message = fleet.connect(timeout=0.5)
        assert not ok and "already in use" in message and "two would fight" in message
    finally:
        other.close()


def test_a_second_swarm_cannot_claim_the_same_drones():
    port = free_port()
    first = Fleet([f"udpin:127.0.0.1:{port}"])
    second = Fleet([f"udpin:127.0.0.1:{port}"])
    first._claim_ports()
    try:
        with pytest.raises(RuntimeError, match="another swarm process"):
            second._claim_ports()
        assert second._claims == []
    finally:
        first.close()
    second._claim_ports()                                   # free again once the first has closed
    second.close()


# ---- found on the second pass --------------------------------------------------------------------

class Heartbeat:
    def __init__(self, component, armed, main_mode):
        self._component = component
        self.autopilot = mavutil.mavlink.MAV_AUTOPILOT_PX4 if component == 1 else mavutil.mavlink.MAV_AUTOPILOT_GENERIC
        self.base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
        self.custom_mode = main_mode << 16

    def get_srcSystem(self):
        return 1

    def get_srcComponent(self):
        return self._component

    def get_type(self):
        return "HEARTBEAT"


def test_only_the_autopilots_heartbeat_says_whether_the_drone_is_armed():
    """A heartbeat from another part of the same aircraft would read as "disarmed, not in OFFBOARD",
    which the fleet now treats as the drone dropping out."""
    link = link_on_a_wire()
    link.target_component = 1
    link._mav.inbox.append(Heartbeat(component=1, armed=True, main_mode=6))
    link.poll()
    assert link.state.armed and link.state.in_offboard
    link._mav.inbox.append(Heartbeat(component=100, armed=False, main_mode=0))     # a camera, say
    link.poll()
    assert link.state.armed and link.state.in_offboard


def test_a_closed_link_can_be_closed_and_polled_again():
    link = link_on_a_wire()
    link._mav.close = lambda: None
    link.close()
    link.close()
    link.poll()
    link.send_setpoint(47.0, 8.0, 10.0)


class StubLink:
    def __init__(self, index, system):
        self.index, self.name, self.connection_string, self.target_system = index, f"drone {index + 1}", "stub", system
        self.closed = False

    def connect(self, timeout):
        return True

    def close(self):
        self.closed = True


def test_two_links_that_hear_the_same_aircraft_are_refused():
    fleet = Fleet(["stub", "stub"])
    fleet.links = [StubLink(0, 1), StubLink(1, 1)]             # type: ignore[list-item]
    ok, message = fleet.connect(timeout=0.2)
    assert not ok and "same aircraft" in message
    assert all(link.closed for link in fleet.links)


def test_a_failed_connection_gives_its_ports_back():
    port = free_port()
    fleet = Fleet([f"udpin:127.0.0.1:{port}"])
    ok, message = fleet.connect(timeout=0.3)                    # nothing is sending: no heartbeat
    assert not ok and "No heartbeat" in message and fleet._claims == []
    again = Fleet([f"udpin:127.0.0.1:{port}"])
    again._claim_ports()                                        # so the next try is not locked out by the last
    again.close()


def test_a_lock_file_that_cannot_be_opened_does_not_stop_the_swarm(monkeypatch):
    import dimos_swarm.fleet as fleet_module

    def refuse(*args, **kwargs):
        raise PermissionError("someone else's lock file")

    monkeypatch.setattr(fleet_module.os, "open", refuse)
    claim = _PortClaim("127.0.0.1", free_port())                # the port check alone still stands
    claim.release()


def test_the_link_checker_does_not_listen_in_on_a_port_that_is_in_use(monkeypatch):
    """It used to open the port anyway, taking telemetry away from whatever was flying the drone."""
    import importlib.util
    import os

    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "check_links.py")
    spec = importlib.util.spec_from_file_location("check_links", path)
    check_links = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(check_links)
    port = free_port()
    monkeypatch.setattr(check_links, "BASE_PORT", port)
    monkeypatch.setattr(check_links, "GCS_PORT", port)
    flying = mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}")     # the swarm, or QGroundControl
    try:
        assert check_links.read_drone(0) == "busy"
        with pytest.raises(OSError):
            check_links.systems_on_gcs_port(0.1)
    finally:
        flying.close()
