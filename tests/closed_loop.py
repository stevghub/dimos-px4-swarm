"""A stand-in for PX4, so the fleet can be tested with drones that actually move.

The other unit tests check the maths of one piece at a time and are told where the drones
are. That cannot show what happens between two drones while they fly. Here each `FakeDrone`
takes the setpoints the fleet sends and flies toward them (a position controller with
velocity feed-forward and limited acceleration, roughly what PX4's multicopter controller
does), and `fly()` steps the fleet's own control tick and the drones together, without
threads and without waiting for real time.

It is NOT PX4. It has no wind, no attitude dynamics and no estimator. It is good for
"do two drones get close?", "does the fleet notice?", "which way round did they go?".
Numbers that depend on real flight dynamics belong to the simulator flight tests in tests/flight/.
"""
from __future__ import annotations

import math
import time

from dimos_swarm import geo
from dimos_swarm.fleet import Fleet
from dimos_swarm.px4_link import PX4_MODES, DroneState

LAT0, LON0 = 47.397742, 8.545594


class FakeDrone:
    """Looks like a `Px4Link` to the fleet; flies like a simple quadcopter."""

    def __init__(self, index: int, north: float, east: float) -> None:
        self.index = index
        self.name = f"drone {index + 1}"
        self.connection_string = "fake"
        self.target_system = index + 1
        self.state = DroneState()
        self.north, self.east, self.alt = north, east, 0.0
        self.vel_north = self.vel_east = 0.0
        self.setpoint: tuple | None = None
        self.setpoint_age = math.inf      # seconds since the last setpoint arrived
        self.setpoints_received = 0
        self.modes_asked: list[str] = []
        self.accept_modes = True
        self.last_status_text = ""
        self.state.main_mode, self.state.sub_mode = PX4_MODES["HOLD"]
        self.report()

    # -- what the fleet calls --

    def poll(self) -> None:
        pass

    def send_setpoint(self, lat, lon, rel_alt, vel_north=0.0, vel_east=0.0, vel_down=0.0, yaw_deg=None,
                      acc_north=0.0, acc_east=0.0) -> None:
        north, east = geo.to_north_east(lat, lon, LAT0, LON0)
        self.setpoint = (north, east, rel_alt, vel_north, vel_east, vel_down, yaw_deg)
        self.setpoint_age = 0.0
        self.setpoints_received += 1

    def set_mode(self, mode: str):
        self.modes_asked.append(mode)
        if not self.accept_modes:
            return False, f"{mode} denied"
        self.state.main_mode, self.state.sub_mode = PX4_MODES[mode]
        return True, mode

    def arm(self):
        self.state.armed = True
        return True, "armed"

    def request_home(self) -> None:
        pass

    def request_message(self, message_id, hz) -> None:
        pass

    def close(self) -> None:
        pass

    # -- the pretend aircraft --

    def report(self) -> None:
        """Telemetry: what GLOBAL_POSITION_INT would carry."""
        s = self.state
        s.lat, s.lon = geo.to_lat_lon(self.north, self.east, LAT0, LON0)
        s.rel_alt = self.alt
        s.vel_north, s.vel_east = self.vel_north, self.vel_east
        s.gps_fix = 3
        s.last_position_time = time.monotonic()

    def step(self, dt: float) -> None:
        s = self.state
        self.setpoint_age += dt
        # Like PX4, it only flies a setpoint stream that is still arriving (PX4 allows half a second).
        if s.armed and s.in_offboard and self.setpoint is not None and self.setpoint_age <= 0.5:
            to_north, to_east, to_alt, ff_north, ff_east, ff_down, yaw = self.setpoint
            want_north = ff_north + 0.95 * (to_north - self.north)
            want_east = ff_east + 0.95 * (to_east - self.east)
            speed = math.hypot(want_north, want_east)
            if speed > 12.0:
                want_north, want_east = want_north / speed * 12.0, want_east / speed * 12.0
            d_north, d_east = want_north - self.vel_north, want_east - self.vel_east
            change, most = math.hypot(d_north, d_east), 4.0 * dt
            if change > most:
                d_north, d_east = d_north / change * most, d_east / change * most
            self.vel_north += d_north
            self.vel_east += d_east
            self.north += self.vel_north * dt
            self.east += self.vel_east * dt
            self.alt += max(-1.5, min(3.0, -ff_down + 1.0 * (to_alt - self.alt))) * dt
            if yaw is not None:
                s.heading = yaw
        elif s.armed and s.mode_name == "LAND":
            self.vel_north = self.vel_east = 0.0
            self.alt = max(0.0, self.alt - 1.0 * dt)
            if self.alt <= 0.0:
                s.armed = False
        else:
            self.vel_north = self.vel_east = 0.0
        self.report()


def airborne_fleet(starts=((0.0, 0.0), (0.0, 3.0), (0.0, 6.0)), altitudes=(10.0, 13.0, 16.0), **kwargs) -> Fleet:
    """A fleet whose drones are already flying at their layers, as they are after a takeoff."""
    fleet = grounded_fleet(starts, **kwargs)
    fleet.altitudes = list(altitudes)
    for i, drone in enumerate(fleet.links):
        drone.alt = altitudes[i]
        drone.state.armed = True
        drone.state.main_mode, drone.state.sub_mode = PX4_MODES["OFFBOARD"]
        drone.report()
        ref = fleet.refs[i]
        ref.north, ref.east, ref.alt = drone.north, drone.east, altitudes[i]
        ref.streaming = ref.engaged = True
    fleet.home = [(drone.north, drone.east) for drone in fleet.links]
    return fleet


def grounded_fleet(starts=((0.0, 0.0), (0.0, 3.0), (0.0, 6.0)), **kwargs) -> Fleet:
    """A fleet on the ground, disarmed, with telemetry arriving."""
    fleet = Fleet([f"udpin:127.0.0.1:{21000 + i}" for i in range(len(starts))], **kwargs)
    fleet.links = [FakeDrone(i, north, east) for i, (north, east) in enumerate(starts)]  # type: ignore[misc]
    fleet.origin = (LAT0, LON0)
    fleet.home = [(drone.north, drone.east) for drone in fleet.links]
    return fleet


class Flight:
    """What was seen while flying: how close any two drones came, and how far each one strayed."""

    def __init__(self) -> None:
        self.closest = math.inf               # metres, in 3D, between any two drones
        self.closest_on_one_level = math.inf  # metres, horizontally, between two drones under 1.5 m apart in height


def fly(fleet: Fleet, seconds: float, dt: float = 0.05, each=None, flight: Flight | None = None) -> Flight:
    """Run the fleet's control tick and the pretend drones together for `seconds` of flying."""
    flight = flight or Flight()
    for step in range(int(round(seconds / dt))):
        fleet._tick(dt)
        for drone in fleet.links:
            drone.step(dt)
        if each is not None:
            each(step * dt)
        for i in range(fleet.count):
            for j in range(i + 1, fleet.count):
                a, b = fleet.links[i], fleet.links[j]
                if not (fleet.airborne(i) and fleet.airborne(j)):
                    continue
                h, v = math.hypot(a.north - b.north, a.east - b.east), abs(a.alt - b.alt)
                flight.closest = min(flight.closest, math.hypot(h, v))
                if v < 1.5:
                    flight.closest_on_one_level = min(flight.closest_on_one_level, h)
    return flight


def fly_until(fleet: Fleet, done, timeout: float, dt: float = 0.05, flight: Flight | None = None) -> bool:
    """Fly until `done()` is true. False if it never was."""
    flown = 0.0
    while flown < timeout:
        if done():
            return True
        fly(fleet, 0.5, dt, flight=flight)
        flown += 0.5
    return done()


def safety_stops(fleet: Fleet) -> list[str]:
    return [event for event in fleet.events if "SAFETY STOP" in event]
