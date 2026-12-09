"""One MAVLink connection to one PX4 drone.

A `Px4Link` does three jobs:
  1. reads telemetry (position, speed, heading, mode, battery),
  2. sends position setpoints, which is how PX4 is flown in OFFBOARD mode,
  3. sends commands (arm, change mode) and waits for PX4's answer.

All socket traffic happens in ONE thread: the fleet's control loop calls
`poll()` and `send_setpoint()` on every tick. Other threads (an agent skill, a
script) never touch the socket. They put a command in a queue with `command()`
and wait; the loop sends it and hands back PX4's acknowledgement. That keeps
pymavlink, which is not thread-safe, out of trouble.

PX4's acknowledgement names the command it answers and nothing else, so two
commands of the same kind in the air at once could not be told apart. `command()`
therefore lets one caller at a time wait on a link; a second caller queues behind it.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass, field

from pymavlink import mavutil

# PX4 flight modes are a (main, sub) pair, not a single number like ArduPilot.
PX4_MAIN_AUTO = 4
PX4_MAIN_OFFBOARD = 6
PX4_MODES: dict[str, tuple[int, int]] = {
    "MANUAL": (1, 0),
    "ALTCTL": (2, 0),
    "POSCTL": (3, 0),
    "TAKEOFF": (4, 2),
    "HOLD": (4, 3),
    "MISSION": (4, 4),
    "RTL": (4, 5),
    "LAND": (4, 6),
    "OFFBOARD": (6, 0),
}

# SET_POSITION_TARGET type_mask: a set bit means "ignore this field".
# We send position, velocity, acceleration and yaw, and ignore only yaw rate (bit 11).
_MASK_FULL = 0b0000_1000_0000_0000
# The same without yaw (bit 10), for when we do not care where the nose points.
_MASK_NO_YAW = 0b0000_1100_0000_0000

# How we identify ourselves on the link. 255 is what ground stations use, so
# stay off it; 191 is MAVLink's "onboard computer" component.
_OUR_SYSTEM_ID = 245
_OUR_COMPONENT_ID = 191

# GPS_RAW_INT.fix_type, in words. 3 or more is good enough to navigate by.
GPS_FIX_NAMES = {
    0: "no GPS", 1: "no fix", 2: "2D fix", 3: "3D fix", 4: "DGPS", 5: "RTK float", 6: "RTK fixed", 7: "static", 8: "PPP",
}
GPS_FIX_3D = 3

_ACK_NAMES = {0: "accepted", 1: "temporarily rejected", 2: "denied", 3: "unsupported", 4: "failed", 5: "in progress"}


@dataclass
class DroneState:
    """Latest telemetry from one drone. `None` means "not received yet"."""

    lat: float | None = None          # degrees
    lon: float | None = None          # degrees
    rel_alt: float = 0.0              # metres above this drone's home
    amsl_alt: float | None = None     # metres above mean sea level
    gps_fix: int = -1                 # GPS_RAW_INT fix type; -1 = not reported yet
    satellites: int = -1              # satellites in use; -1 = not reported yet
    gps_accuracy: float | None = None # the receiver's own estimate of its horizontal error, metres
    vel_north: float = 0.0            # m/s
    vel_east: float = 0.0             # m/s
    vel_down: float = 0.0             # m/s
    heading: float = 0.0              # compass degrees
    armed: bool = False
    main_mode: int = 0
    sub_mode: int = 0
    landed: bool = True
    battery_pct: int = -1
    home_lat: float | None = None
    home_lon: float | None = None
    last_position_time: float = 0.0   # time.monotonic() of the last position message
    last_heartbeat_time: float = 0.0

    @property
    def mode_name(self) -> str:
        for name, (main, sub) in PX4_MODES.items():
            if main == self.main_mode and (main != PX4_MAIN_AUTO or sub == self.sub_mode):
                return name
        return f"main={self.main_mode},sub={self.sub_mode}"

    @property
    def in_offboard(self) -> bool:
        return self.main_mode == PX4_MAIN_OFFBOARD

    @property
    def gps_fix_name(self) -> str:
        return GPS_FIX_NAMES.get(self.gps_fix, "unknown") if self.gps_fix >= 0 else "not reported"

    @property
    def gps_ok(self) -> bool:
        """Good enough to navigate by. An unreported fix counts as OK: we then rely on PX4's own checks."""
        return self.gps_fix < 0 or self.gps_fix >= GPS_FIX_3D

    def position_age(self) -> float:
        return time.monotonic() - self.last_position_time if self.last_position_time else float("inf")


@dataclass
class _PendingCommand:
    command: int
    params: tuple[float, ...]
    done: threading.Event = field(default_factory=threading.Event)
    result: int | None = None
    wait: bool = True        # False: a request nobody waits on; its acknowledgement is ignored


class Px4Link:
    def __init__(self, index: int, connection_string: str) -> None:
        self.index = index                      # 0-based position in the fleet
        self.name = f"drone {index + 1}"
        self.connection_string = connection_string
        self.state = DroneState()
        self.connected = False
        self.target_system = 0
        self.target_component = 1
        self._mav: mavutil.mavfile | None = None
        self._outbox: queue.Queue[_PendingCommand] = queue.Queue()
        self._waiting: dict[int, _PendingCommand] = {}
        self._command_lock = threading.Lock()   # one caller at a time waits for an answer on this link
        self._last_heartbeat_sent = 0.0
        self.last_status_text = ""
        self.last_status_time = 0.0             # time.monotonic() when that text arrived

    # ---- connecting -------------------------------------------------------

    def connect(self, timeout: float = 30.0) -> bool:
        """Open the socket and wait for PX4's heartbeat. Call before the loop starts."""
        self._mav = mavutil.mavlink_connection(
            self.connection_string,
            source_system=_OUR_SYSTEM_ID,
            source_component=_OUR_COMPONENT_ID,
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = self._mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            # Several things send heartbeats (ground stations, cameras). Only an
            # autopilot counts as "the drone".
            if msg is not None and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                self.target_system = msg.get_srcSystem()
                self.target_component = msg.get_srcComponent()
                self._on_heartbeat(msg)
                self.connected = True
                return True
        return False

    def close(self) -> None:
        mav, self._mav = self._mav, None
        if mav is not None:
            mav.close()
        self.connected = False

    # ---- called by the control loop only ----------------------------------

    def poll(self) -> None:
        """Read every waiting message, update `state`, and send queued commands."""
        mav = self._mav      # one look: `close()` on another thread may clear it
        if mav is None:
            return
        while True:
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != self.target_system:
                continue  # not from our drone (for example a ground station on the same link)
            kind = msg.get_type()
            if kind == "GLOBAL_POSITION_INT":
                s = self.state
                s.lat, s.lon = msg.lat / 1e7, msg.lon / 1e7
                s.rel_alt = msg.relative_alt / 1000.0
                s.amsl_alt = msg.alt / 1000.0
                s.vel_north, s.vel_east, s.vel_down = msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0
                if msg.hdg != 65535:
                    s.heading = msg.hdg / 100.0
                s.last_position_time = time.monotonic()
            elif kind == "HEARTBEAT":
                # Only the autopilot's own heartbeat says what mode the drone is in and whether it is
                # armed. Another component of the same aircraft (a camera, a companion computer) sends
                # heartbeats too, and taking one of those for the autopilot's would read as "disarmed".
                if (
                    msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                    and msg.get_srcComponent() == self.target_component
                ):
                    self._on_heartbeat(msg)
            elif kind == "GPS_RAW_INT":
                self.state.gps_fix = int(msg.fix_type)
                self.state.satellites = int(msg.satellites_visible) if msg.satellites_visible != 255 else -1
                h_acc = getattr(msg, "h_acc", 0)   # millimetres; 0 when the receiver does not say
                self.state.gps_accuracy = h_acc / 1000.0 if h_acc else None
            elif kind == "EXTENDED_SYS_STATE":
                self.state.landed = msg.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            elif kind == "HOME_POSITION":
                self.state.home_lat, self.state.home_lon = msg.latitude / 1e7, msg.longitude / 1e7
            elif kind in ("SYS_STATUS", "BATTERY_STATUS"):
                self.state.battery_pct = int(msg.battery_remaining)
            elif kind == "STATUSTEXT":
                self.last_status_text = str(msg.text)
                self.last_status_time = time.monotonic()
            elif kind == "COMMAND_ACK":
                pending = self._waiting.get(msg.command)
                # "in progress" is not a final answer; keep waiting for the real one.
                if pending is not None and msg.result != mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
                    pending.result = msg.result
                    pending.done.set()
                    del self._waiting[msg.command]

        # Send whatever other threads queued.
        while True:
            try:
                pending = self._outbox.get_nowait()
            except queue.Empty:
                break
            if pending.wait:
                self._waiting[pending.command] = pending
            p = pending.params + (0.0,) * (7 - len(pending.params))
            mav.mav.command_long_send(self.target_system, self.target_component, pending.command, 0, *p[:7])

        # Tell PX4 we are alive once a second.
        now = time.monotonic()
        if now - self._last_heartbeat_sent >= 1.0:
            mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
            )
            self._last_heartbeat_sent = now

    def send_setpoint(
        self,
        lat: float,
        lon: float,
        rel_alt: float,
        vel_north: float = 0.0,
        vel_east: float = 0.0,
        vel_down: float = 0.0,
        yaw_deg: float | None = None,
        acc_north: float = 0.0,
        acc_east: float = 0.0,
    ) -> None:
        """Tell PX4 where to be, how fast it should be moving there, and whether it is
        speeding up or slowing down.

        Position alone would make the drone chase a moving target from behind.
        Velocity and acceleration are "feed-forward" hints: they tell PX4 what
        the target is about to do, so it leans into a turn or starts braking
        at the right moment instead of reacting late and overshooting.
        """
        mav = self._mav
        if mav is None:
            return
        mask = _MASK_NO_YAW if yaw_deg is None else _MASK_FULL
        mav.mav.set_position_target_global_int_send(
            0,
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mask,
            int(lat * 1e7),
            int(lon * 1e7),
            rel_alt,
            vel_north,
            vel_east,
            vel_down,
            acc_north,
            acc_east,
            0.0,
            math.radians(yaw_deg) if yaw_deg is not None else 0.0,
            0.0,
        )

    # ---- called by any thread ----------------------------------------------

    def command(self, command: int, *params: float, timeout: float = 3.0) -> tuple[bool, str]:
        """Queue a MAVLink command and wait for PX4's answer. Returns (accepted, reason)."""
        pending = _PendingCommand(command, tuple(float(p) for p in params))
        with self._command_lock:
            self._outbox.put(pending)
            if not pending.done.wait(timeout):
                if self._waiting.get(command) is pending:
                    del self._waiting[command]
                return False, "no answer from PX4"
        accepted = pending.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
        return accepted, _ACK_NAMES.get(pending.result, f"result {pending.result}")

    def recent_status_text(self, within_s: float = 5.0) -> str:
        """PX4's latest status message, if it is recent enough to be about what was just asked."""
        if self.last_status_text and time.monotonic() - self.last_status_time <= within_s:
            return self.last_status_text
        return ""

    def set_mode(self, mode: str, timeout: float = 4.0) -> tuple[bool, str]:
        """Ask for a flight mode and confirm it from PX4's own heartbeat."""
        main, sub = PX4_MODES[mode]
        ok, why = self.command(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            main,
            sub,
        )
        if not ok:
            return False, f"{mode} {why}"
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            s = self.state
            if s.main_mode == main and (main != PX4_MAIN_AUTO or s.sub_mode == sub):
                return True, mode
            time.sleep(0.05)
        return False, f"asked for {mode} but PX4 reports {self.state.mode_name}"

    def arm(self) -> tuple[bool, str]:
        ok, why = self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if not ok:
            said = self.recent_status_text()
            hint = f" ({said})" if said else ""
            return False, f"arming {why}{hint}"
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if self.state.armed:
                return True, "armed"
            time.sleep(0.05)
        return False, "arm accepted but PX4 still reports disarmed"

    def request_home(self) -> None:
        """PX4 does not always stream HOME_POSITION on the offboard link; ask once."""
        self._outbox.put(
            _PendingCommand(
                mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                (float(mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION),),
                wait=False,
            )
        )

    def request_message(self, message_id: int, hz: float) -> None:
        """Ask PX4 to send a message regularly on this link (it does not send everything by default)."""
        self._outbox.put(
            _PendingCommand(
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, (float(message_id), 1_000_000.0 / hz), wait=False
            )
        )

    # ---- internals ---------------------------------------------------------

    def _on_heartbeat(self, msg) -> None:  # type: ignore[no-untyped-def]
        s = self.state
        s.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        s.main_mode = (msg.custom_mode >> 16) & 0xFF
        s.sub_mode = (msg.custom_mode >> 24) & 0xFF
        s.last_heartbeat_time = time.monotonic()
