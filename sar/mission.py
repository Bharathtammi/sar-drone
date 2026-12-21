"""Search-and-rescue mission state machine.

TAKEOFF -> SEARCH (lawnmower @ search alt)
        -> INVESTIGATE (fly over the detection, descend to confirm alt)
        -> CONFIRM (need N detections within a time window, else false alarm)
        -> RESCUE (report GPS, descend to hover alt, play voice, hover)
        -> RESUME (climb straight up to search alt) -> SEARCH ... -> RTL -> DONE

Safety checks run every tick, before the state logic:
  * pilot switched out of GUIDED  -> stop sending commands (pilot has control)
  * battery below threshold       -> RTL
"""
from __future__ import annotations

import enum
import logging
import time
from dataclasses import dataclass, field

from . import geo

log = logging.getLogger(__name__)


class State(enum.Enum):
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    INVESTIGATE = "INVESTIGATE"
    CONFIRM = "CONFIRM"
    RESCUE = "RESCUE"
    RESUME = "RESUME"
    RTL = "RTL"
    DONE = "DONE"


class RealClock:
    now = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)


class SimClock:
    """Simulation clock. speed=None: instant (tests). speed=N: runs N times faster than real time."""

    def __init__(self, speed: float | None = None):
        self.t = 0.0
        self.speed = speed

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        if self.speed:
            time.sleep(dt / self.speed)


@dataclass
class Victim:
    id: int
    lat: float
    lon: float
    detections: int


@dataclass
class Candidate:
    lat: float
    lon: float
    hits: list[tuple[float, float]] = field(default_factory=list)
    frames: int = 0


class Mission:
    TICK_S = 0.2
    TELEMETRY_S = 1.0

    def __init__(self, cfg, vehicle, camera, detector, voice, reporter, clock=None):
        self.cfg = cfg
        self.v = vehicle
        self.camera = camera
        self.detector = detector
        self.voice = voice
        self.reporter = reporter
        self.clock = clock or RealClock()

        self.state: State | None = None
        self.state_entered = 0.0
        self.waypoints: list[tuple[float, float]] = []
        self.wp_index = 0
        self.candidate: Candidate | None = None
        self.victims: list[Victim] = []
        self.false_alarms: list[tuple[float, float]] = []
        self.abort_reason: str | None = None
        self._hover_reached_at: float | None = None
        self._last_voice = -1e9

    # ------------------------------------------------------------------ helpers
    def _enter(self, state: State):
        if state != self.state:
            log.info("[%7.1fs] %s -> %s", self.clock.now(), self.state and self.state.value, state.value)
            self.reporter.event(f"{self.state.value if self.state else 'START'} → {state.value}")
        self.state = state
        self.state_entered = self.clock.now()
        getattr(self, f"_on_enter_{state.value.lower()}", lambda: None)()

    def _elapsed(self):
        return self.clock.now() - self.state_entered

    def _arrived(self, lat, lon, alt):
        s = self.v.state
        sc = self.cfg.safety
        return (geo.distance_m(s.lat, s.lon, lat, lon) <= sc.arrive_tolerance_m
                and abs(s.alt_m - alt) <= sc.alt_tolerance_m)

    def _goto(self, lat, lon, alt):
        alt = min(alt, self.cfg.safety.max_altitude_m)
        self.v.goto(lat, lon, alt)

    def _current_wp(self):
        return self.waypoints[self.wp_index]

    def _detections_on_ground(self):
        """Run the detector and project each detection to a GPS position."""
        s = self.v.state
        dets = self.detector.detect(self.camera.read())
        out = []
        for d in dets:
            if d.confidence < self.cfg.detector.confidence:
                continue
            n, e = geo.image_to_ground_offset(d.cx, d.cy, s.alt_m, s.heading_deg,
                                              self.cfg.camera.hfov_deg, self.cfg.camera.vfov_deg)
            out.append(geo.offset_to_latlon(s.lat, s.lon, n, e))
        return out

    def _is_known(self, lat, lon):
        c = self.cfg.confirm
        return (any(geo.distance_m(lat, lon, v.lat, v.lon) < c.dedupe_radius_m for v in self.victims)
                or any(geo.distance_m(lat, lon, a, b) < c.false_alarm_radius_m for a, b in self.false_alarms))

    # ------------------------------------------------------------------ main loop
    def run(self, max_duration_s: float = 3600):
        self.v.connect()
        self.v.prepare()
        home = self.v.home
        self.waypoints = [geo.offset_to_latlon(home[0], home[1], n, e)
                          for n, e in geo.lawnmower(self.cfg.search.length_m,
                                                    self.cfg.search.width_m,
                                                    self.cfg.search.lane_spacing_m)]
        log.info("search pattern: %d waypoints", len(self.waypoints))
        self.reporter.plan(home, self.waypoints, self.cfg.search.altitude_m,
                           self.cfg.camera.hfov_deg, self.cfg.camera.vfov_deg)
        self._enter(State.TAKEOFF)
        start = self.clock.now()
        last_tm = -1e9
        while self.state != State.DONE:
            self.v.update()
            self.step()
            if self.clock.now() - last_tm >= self.TELEMETRY_S:
                last_tm = self.clock.now()
                self._send_telemetry()
            if self.clock.now() - start > max_duration_s and self.state != State.RTL:
                self._abort("mission time limit reached")
            self.clock.sleep(self.TICK_S)
        self._send_telemetry()
        summary = f"mission finished: {len(self.victims)} victim(s) found" + \
            (f", aborted: {self.abort_reason}" if self.abort_reason else "")
        log.info(summary)
        self.reporter.event(summary, "warning" if self.abort_reason else "info")
        return self.victims

    def _send_telemetry(self):
        self.reporter.telemetry(self.v.state, self.state.value, self.wp_index, len(self.victims))

    def _abort(self, reason):
        log.warning("ABORT: %s -> RTL", reason)
        self.reporter.event(f"ABORT: {reason}, returning home", "warning")
        self.abort_reason = reason
        self._enter(State.RTL)

    def step(self):
        s = self.v.state
        if self.state not in (State.RTL, State.DONE):
            if s.mode != "GUIDED":
                log.warning("mode changed to %s by pilot/autopilot: mission stops commanding", s.mode)
                self.abort_reason = f"mode changed to {s.mode}"
                self._enter(State.DONE)
                return
            if s.battery_pct is not None and s.battery_pct < self.cfg.safety.min_battery_pct:
                self._abort(f"battery {s.battery_pct:.0f}%")
                return
        getattr(self, f"_step_{self.state.value.lower()}")()

    # ------------------------------------------------------------------ states
    def _on_enter_takeoff(self):
        self.v.takeoff(self.cfg.search.altitude_m)

    def _step_takeoff(self):
        if self.v.state.alt_m >= self.cfg.search.altitude_m - self.cfg.safety.alt_tolerance_m:
            self.v.set_speed(self.cfg.search.speed_m_s)
            self._enter(State.SEARCH)
        elif self._elapsed() > 120:
            self._abort("takeoff did not reach search altitude")

    def _on_enter_search(self):
        self._goto(*self._current_wp(), self.cfg.search.altitude_m)

    def _step_search(self):
        for lat, lon in self._detections_on_ground():
            if not self._is_known(lat, lon):
                s = self.v.state
                log.info("possible person at %.6f, %.6f (drone %.6f, %.6f alt %.1f m hdg %.0f)",
                         lat, lon, s.lat, s.lon, s.alt_m, s.heading_deg)
                self.candidate = Candidate(lat, lon)
                self._enter(State.INVESTIGATE)
                return
        if self._arrived(*self._current_wp(), self.cfg.search.altitude_m):
            self.wp_index += 1
            if self.wp_index >= len(self.waypoints):
                log.info("search area covered")
                self._enter(State.RTL)
                return
            self._goto(*self._current_wp(), self.cfg.search.altitude_m)

    def _on_enter_investigate(self):
        self._goto(self.candidate.lat, self.candidate.lon, self.cfg.confirm.altitude_m)

    def _step_investigate(self):
        if self._arrived(self.candidate.lat, self.candidate.lon, self.cfg.confirm.altitude_m):
            self._enter(State.CONFIRM)
        elif self._elapsed() > 90:
            self.false_alarms.append((self.candidate.lat, self.candidate.lon))
            self._enter(State.RESUME)

    def _on_enter_confirm(self):
        self.candidate.hits = []
        self.candidate.frames = 0

    def _step_confirm(self):
        c = self.candidate
        cc = self.cfg.confirm
        c.frames += 1
        near = [(lat, lon) for lat, lon in self._detections_on_ground()
                if geo.distance_m(lat, lon, c.lat, c.lon) <= cc.refine_radius_m]
        if near:
            c.hits.append(near[0])   # at most one hit per frame
        if (c.frames >= cc.min_frames and len(c.hits) >= cc.min_detections
                and len(c.hits) / c.frames >= cc.min_hit_ratio):
            c.lat = sum(h[0] for h in c.hits) / len(c.hits)
            c.lon = sum(h[1] for h in c.hits) / len(c.hits)
            victim = Victim(len(self.victims) + 1, c.lat, c.lon, len(c.hits))
            self.victims.append(victim)
            # report BEFORE descending, so the position is out even if something goes wrong lower down
            self.reporter.report(victim.id, victim.lat, victim.lon, victim.detections)
            self._enter(State.RESCUE)
        elif self._elapsed() > self.cfg.confirm.window_s:
            log.info("not confirmed (%d hits in %d frames): false alarm", len(c.hits), c.frames)
            self.reporter.event(f"false alarm rejected ({len(c.hits)}/{c.frames} frames)")
            self.false_alarms.append((c.lat, c.lon))
            self._enter(State.RESUME)

    def _on_enter_rescue(self):
        self._hover_reached_at = None
        self._goto(self.candidate.lat, self.candidate.lon, self.cfg.hover.altitude_m)

    def _step_rescue(self):
        now = self.clock.now()
        if self._hover_reached_at is None:
            if self._arrived(self.candidate.lat, self.candidate.lon, self.cfg.hover.altitude_m):
                self._hover_reached_at = now
                log.info("hovering at %.1f m over victim", self.cfg.hover.altitude_m)
            return
        if now - self._last_voice >= self.cfg.hover.voice_repeat_s:
            self.voice.announce()
            self._last_voice = now
        if now - self._hover_reached_at >= self.cfg.hover.duration_s:
            self._enter(State.RESUME)

    def _on_enter_resume(self):
        s = self.v.state
        self._goto(s.lat, s.lon, self.cfg.search.altitude_m)   # straight up first: avoid trees
        self._resume_point = (s.lat, s.lon)

    def _step_resume(self):
        if self._arrived(*self._resume_point, self.cfg.search.altitude_m):
            self.candidate = None
            self._enter(State.SEARCH)

    def _on_enter_rtl(self):
        self.v.rtl()

    def _step_rtl(self):
        if not self.v.state.armed:
            self._enter(State.DONE)

    def _step_done(self):
        pass
