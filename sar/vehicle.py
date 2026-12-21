"""Vehicle backends.

* SimVehicle     - built-in kinematic simulator (no SITL needed), for dry runs and tests.
* MavlinkVehicle - real Pixhawk / ArduPilot SITL over MAVLink (pymavlink), ArduCopter GUIDED mode.
"""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass

from . import geo

log = logging.getLogger(__name__)


@dataclass
class VehicleState:
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0            # relative to home
    heading_deg: float = 0.0
    battery_pct: float | None = None
    armed: bool = False
    mode: str = "UNKNOWN"
    gps_fix: int = 0              # 3 = 3D fix
    satellites: int = 0


class Vehicle:
    """Interface used by the mission."""
    state: VehicleState
    home: tuple[float, float] | None = None

    def connect(self) -> None: ...
    def prepare(self) -> None: ...          # wait for GPS, GUIDED mode, arm (blocking)
    def update(self) -> None: ...           # pull fresh telemetry (non-blocking)
    def takeoff(self, alt_m: float) -> None: ...
    def goto(self, lat: float, lon: float, alt_m: float) -> None: ...
    def set_speed(self, speed_m_s: float) -> None: ...
    def rtl(self) -> None: ...


class SimVehicle(Vehicle):
    """Simple point-mass copter. Time comes from an injected clock so tests can run instantly."""

    def __init__(self, clock, home=(30.6187, -96.3365), speed_m_s=5.0, climb_m_s=2.0,
                 battery_drain_pct_s=0.03):
        self.clock = clock
        self.state = VehicleState(lat=home[0], lon=home[1], battery_pct=100.0,
                                  gps_fix=3, satellites=12, mode="STABILIZE")
        self.home = home
        self.speed = speed_m_s
        self.climb = climb_m_s
        self.drain = battery_drain_pct_s
        self.target: tuple[float, float, float] | None = None
        self._last = clock.now()

    def connect(self):
        log.info("sim vehicle ready at %.6f, %.6f", *self.home)

    def prepare(self):
        self.state.mode = "GUIDED"
        self.state.armed = True
        log.info("sim: GUIDED, armed")

    def takeoff(self, alt_m):
        self.target = (self.state.lat, self.state.lon, alt_m)

    def goto(self, lat, lon, alt_m):
        self.target = (lat, lon, alt_m)

    def set_speed(self, speed_m_s):
        self.speed = speed_m_s

    def rtl(self):
        self.state.mode = "RTL"
        self.target = (self.home[0], self.home[1], max(self.state.alt_m, 15.0))

    def update(self):
        now = self.clock.now()
        dt, self._last = now - self._last, now
        s = self.state
        if not s.armed or self.target is None:
            return
        s.battery_pct = max(0.0, s.battery_pct - self.drain * dt)
        tlat, tlon, talt = self.target
        n, e = geo.latlon_to_offset(s.lat, s.lon, tlat, tlon)
        dist = math.hypot(n, e)
        if dist > 0.01:
            step = min(dist, self.speed * dt)
            s.lat, s.lon = geo.offset_to_latlon(s.lat, s.lon, n / dist * step, e / dist * step)
            s.heading_deg = math.degrees(math.atan2(e, n)) % 360
        dz = talt - s.alt_m
        s.alt_m += math.copysign(min(abs(dz), self.climb * dt), dz)
        if s.mode == "RTL" and dist < 0.5:
            if s.alt_m > 0.05:
                self.target = (tlat, tlon, 0.0)
            else:
                s.alt_m = 0.0
                s.armed = False
                log.info("sim: landed and disarmed")


class MavlinkVehicle(Vehicle):
    """ArduCopter over MAVLink. Works with a Pixhawk (serial/telemetry) or ArduPilot SITL."""

    def __init__(self, connection: str, baud: int = 57600, start_trigger: str = "auto"):
        if start_trigger not in ("auto", "guided_switch"):
            raise ValueError(f"unknown start_trigger {start_trigger!r}")
        self.start_trigger = start_trigger
        from pymavlink import mavutil  # imported lazily so the sim works without it
        self.mavutil = mavutil
        self.mav = mavutil.mavlink
        self.master = mavutil.mavlink_connection(connection, baud=baud, source_system=255)
        self.state = VehicleState()
        self.home = None

    # -- low level -----------------------------------------------------------------
    def _command(self, cmd, *params):
        p = list(params) + [0] * (7 - len(params))
        self.master.mav.command_long_send(self.master.target_system, self.master.target_component,
                                          cmd, 0, *p)

    def _set_interval(self, msg_id, hz):
        self._command(self.mav.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, int(1e6 / hz))

    def _wait(self, predicate, timeout_s, what):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            self.update()
            if predicate():
                return
            time.sleep(0.1)
        raise TimeoutError(f"timed out waiting for {what}")

    # -- interface -----------------------------------------------------------------
    def connect(self):
        log.info("waiting for heartbeat...")
        self.master.wait_heartbeat(timeout=30)
        log.info("heartbeat from system %d", self.master.target_system)
        self._set_interval(self.mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)
        self._set_interval(self.mav.MAVLINK_MSG_ID_SYS_STATUS, 1)
        self._set_interval(self.mav.MAVLINK_MSG_ID_GPS_RAW_INT, 1)

    def update(self):
        s = self.state
        while (msg := self.master.recv_match(blocking=False)) is not None:
            t = msg.get_type()
            if t == "GLOBAL_POSITION_INT":
                s.lat, s.lon = msg.lat / 1e7, msg.lon / 1e7
                s.alt_m = msg.relative_alt / 1000.0
                if msg.hdg != 65535:
                    s.heading_deg = msg.hdg / 100.0
            elif t == "SYS_STATUS":
                s.battery_pct = None if msg.battery_remaining < 0 else float(msg.battery_remaining)
            elif t == "GPS_RAW_INT":
                s.gps_fix, s.satellites = msg.fix_type, msg.satellites_visible
            elif t == "HEARTBEAT":
                # only trust heartbeats from the autopilot itself
                if (msg.get_srcSystem() == self.master.target_system
                        and msg.autopilot != self.mav.MAV_AUTOPILOT_INVALID):
                    s.armed = bool(msg.base_mode & self.mav.MAV_MODE_FLAG_SAFETY_ARMED)
                    s.mode = self.mavutil.mode_string_v10(msg)
            elif t == "STATUSTEXT":
                log.info("autopilot: %s", msg.text)

    def _set_mode(self, name):
        mapping = self.master.mode_mapping()
        if name not in mapping:
            raise ValueError(f"mode {name} not supported by this autopilot")
        self.master.set_mode(mapping[name])

    def prepare(self):
        s = self.state
        log.info("waiting for 3D GPS fix...")
        self._wait(lambda: s.gps_fix >= 3 and s.satellites >= 6, 120, "GPS fix")
        self.home = (s.lat, s.lon)
        if self.start_trigger == "guided_switch":
            # Require a real switch *transition* into GUIDED, so a vehicle left in GUIDED
            # (or a service restart) never launches a mission on its own.
            log.info("READY. Waiting for the pilot to switch to a non-GUIDED mode, then to GUIDED to start.")
            while s.mode == "GUIDED" or s.mode == "UNKNOWN":
                self.update()
                time.sleep(0.1)
            while s.mode != "GUIDED":
                self.update()
                time.sleep(0.1)
            log.info("pilot selected GUIDED: starting mission")
        else:
            self._set_mode("GUIDED")
            self._wait(lambda: s.mode == "GUIDED", 10, "GUIDED mode")
        # Pre-arm checks (EKF converged, home set, accels consistent) often take 30-60 s after boot,
        # so keep retrying instead of failing on the first refusal.
        log.info("arming (retrying until pre-arm checks pass)...")
        deadline = time.monotonic() + 90
        while not s.armed:
            if s.mode != "GUIDED":
                raise RuntimeError(f"mode changed to {s.mode} before arming: not starting")
            if time.monotonic() > deadline:
                raise TimeoutError("could not arm within 90 s (see autopilot pre-arm messages above)")
            self.master.arducopter_arm()
            try:
                self._wait(lambda: s.armed, 3, "arming")
            except TimeoutError:
                pass
        self.home = (s.lat, s.lon)   # position at arming = home
        log.info("armed at %.6f, %.6f", *self.home)

    def takeoff(self, alt_m):
        self._command(self.mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)

    def goto(self, lat, lon, alt_m):
        position_only = 0b110111111000
        self.master.mav.set_position_target_global_int_send(
            0, self.master.target_system, self.master.target_component,
            self.mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, position_only,
            int(lat * 1e7), int(lon * 1e7), alt_m, 0, 0, 0, 0, 0, 0, 0, 0)

    def set_speed(self, speed_m_s):
        self._command(self.mav.MAV_CMD_DO_CHANGE_SPEED, 1, speed_m_s, -1)

    def rtl(self):
        self._set_mode("RTL")
