"""Search-and-rescue mission state machine.

TAKEOFF -> SEARCH (lawnmower @ search alt)
        -> INVESTIGATE (fly over the detection, descend to confirm alt)
        -> CONFIRM (need N detections within a time window, else false alarm)
        -> REVIEW  (optional: hold, send the snapshot to the ground station, operator confirms/rejects)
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
from .snapshot import make_snapshot

log = logging.getLogger(__name__)


class State(enum.Enum):
    TAKEOFF = "TAKEOFF"
    SEARCH = "SEARCH"
    INVESTIGATE = "INVESTIGATE"
    CONFIRM = "CONFIRM"
    REVIEW = "REVIEW"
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
    best: tuple = (0.0, None, None)    # (confidence, frame, detection) of the clearest hit, for the operator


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
        self._review_id = 0
        self._review_sent = -1e9
        self._saved_speed = None
        self._snapshot = (None, None)

    # ------------------------------------------------------------------ helpers
    def _enter(self, state: State):
        if self.state is not None and state != self.state:
            getattr(self, f"_on_exit_{self.state.value.lower()}", lambda _next: None)(state)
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

    def _detections_on_ground(self, frame=None):
        """Run the detector and project each detection to a GPS position: [(lat, lon, detection)]."""
        s = self.v.state
        dets = self.detector.detect(frame if frame is not None else self.camera.read())
        out = []
        for d in dets:
            if d.confidence < self.cfg.detector.confidence:
                continue
            n, e = geo.image_to_ground_offset(d.cx, d.cy, s.alt_m, s.heading_deg,
                                              self.cfg.camera.hfov_deg, self.cfg.camera.vfov_deg)
            out.append((*geo.offset_to_latlon(s.lat, s.lon, n, e), d))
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
        if self.cfg.operator.enabled and not self.reporter.can_ask_operator():
            log.info("operator check enabled but no ground station configured: the drone decides alone")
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
        for lat, lon, _ in self._detections_on_ground():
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
        frame = self.camera.read()
        near = [(lat, lon, d) for lat, lon, d in self._detections_on_ground(frame)
                if geo.distance_m(lat, lon, c.lat, c.lon) <= cc.refine_radius_m]
        if near:
            lat, lon, d = near[0]    # at most one hit per frame
            c.hits.append((lat, lon))
            if d.confidence > c.best[0]:
                c.best = (d.confidence, frame, d)
        if (c.frames >= cc.min_frames and len(c.hits) >= cc.min_detections
                and len(c.hits) / c.frames >= cc.min_hit_ratio):
            c.lat = sum(h[0] for h in c.hits) / len(c.hits)
            c.lon = sum(h[1] for h in c.hits) / len(c.hits)
            if self.cfg.operator.enabled and self.reporter.can_ask_operator():
                self._enter(State.REVIEW)
            else:
                self._accept_victim(None)
        elif self._elapsed() > self.cfg.confirm.window_s:
            log.info("not confirmed (%d hits in %d frames): false alarm", len(c.hits), c.frames)
            self._reject(f"false alarm rejected ({len(c.hits)}/{c.frames} frames)")

    def _accept_victim(self, operator):
        c = self.candidate
        victim = Victim(len(self.victims) + 1, c.lat, c.lon, len(c.hits))
        self.victims.append(victim)
        # report BEFORE descending, so the position is out even if something goes wrong lower down
        self.reporter.report(victim.id, victim.lat, victim.lon, victim.detections, operator)
        self._enter(State.RESCUE)

    def _reject(self, text):
        self.reporter.event(text)
        self.false_alarms.append((self.candidate.lat, self.candidate.lon))
        self._enter(State.RESUME)

    # The drone holds at confirm altitude (GUIDED keeps the last target) while the operator looks.
    def _on_enter_review(self):
        self._review_id += 1
        self._review_sent = -1e9
        c = self.candidate
        self._snapshot = make_snapshot(c.best[1], c.best[2])
        log.info("asking operator to check candidate #%d (%d/%d frames)", self._review_id, len(c.hits), c.frames)
        self.reporter.event(f"possible person: waiting for operator (auto-{self.cfg.operator.on_timeout} "
                            f"in {self.cfg.operator.timeout_s:.0f} s)", "warning")
        # simulator running faster than real time: slow to real time so a human can answer
        if getattr(self.clock, "speed", None):
            self._saved_speed, self.clock.speed = self.clock.speed, 1.0

    def _on_exit_review(self, next_state):
        if self._saved_speed is not None:
            self.clock.speed, self._saved_speed = self._saved_speed, None
        if next_state not in (State.RESCUE, State.RESUME):      # left by a safety abort / pilot takeover
            self.reporter.review_status(self._review_id, "aborted")

    def _step_review(self):
        op, c = self.cfg.operator, self.candidate
        for d in self.reporter.poll_decisions():
            if d["id"] != self._review_id:
                continue                                    # late answer to an older request
            if d["decision"] == "confirm":
                log.info("operator CONFIRMED candidate #%d", self._review_id)
                self.reporter.review_status(self._review_id, "confirmed")
                self._accept_victim("confirmed")
            else:
                log.info("operator REJECTED candidate #%d", self._review_id)
                self.reporter.review_status(self._review_id, "rejected")
                self._reject("operator rejected the detection: false alarm")
            return
        if self._elapsed() > op.timeout_s:
            log.warning("no operator answer in %.0f s: %s", op.timeout_s, op.on_timeout)
            self.reporter.review_status(self._review_id, f"timeout_{op.on_timeout}")
            if op.on_timeout == "rescue":
                self._accept_victim("no answer")
            else:
                self._reject("no operator answer: treated as false alarm")
            return
        if self.clock.now() - self._review_sent >= op.resend_s:
            self._review_sent = self.clock.now()
            self.reporter.review(self._review_id, c.lat, c.lon, len(c.hits), c.frames, c.best[0],
                                 op.timeout_s, op.on_timeout, *self._snapshot)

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
