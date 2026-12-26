"""Voice announcement and victim reporting."""
from __future__ import annotations

import json
import logging
import socket
import time

log = logging.getLogger(__name__)


class ConsoleVoice:
    def __init__(self, cfg):
        self.message = cfg.message

    def announce(self):
        log.info('VOICE: "%s"', self.message)


class DFPlayerVoice:
    """DFPlayer Mini MP3 module on a serial port (9600 baud).

    Put the recorded message on the SD card as 0001.mp3 (track 1).
    """
    CMD_PLAY_TRACK = 0x03
    CMD_VOLUME = 0x06

    def __init__(self, cfg):
        import serial
        self.ser = serial.Serial(cfg.port, 9600, timeout=1)
        self.track = cfg.track
        time.sleep(1.0)  # module boot
        self._send(self.CMD_VOLUME, max(0, min(30, cfg.volume)))

    def _send(self, cmd, param):
        hi, lo = (param >> 8) & 0xFF, param & 0xFF
        checksum = (-(0xFF + 0x06 + cmd + 0x00 + hi + lo)) & 0xFFFF
        frame = bytes([0x7E, 0xFF, 0x06, cmd, 0x00, hi, lo, checksum >> 8, checksum & 0xFF, 0xEF])
        self.ser.write(frame)

    def announce(self):
        log.info("VOICE: playing track %d", self.track)
        self._send(self.CMD_PLAY_TRACK, self.track)


def make_voice(cfg):
    return DFPlayerVoice(cfg) if cfg.type == "dfplayer" else ConsoleVoice(cfg)


class Reporter:
    """Writes each found victim to a JSONL file and sends JSON messages to the ground station via UDP.

    Message types (field "type"): plan, telemetry, event, victim, review, review_status.
    See groundstation/server.py. The ground station answers a review with a "decision" datagram sent
    back to this socket's address, so no extra port has to be opened on the drone.
    """
    DECISIONS = ("confirm", "reject")

    def __init__(self, cfg):
        self.cfg = cfg
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if cfg.udp_host else None
        if self.sock:
            # allows udp_host to be a broadcast address (e.g. 10.42.0.255 = every laptop on the drone's hotspot)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.sock.setblocking(False)

    def can_ask_operator(self) -> bool:
        return self.sock is not None

    def poll_decisions(self) -> list[dict]:
        """Operator decisions received since the last call: [{"id": int, "decision": "confirm"|"reject"}]."""
        out = []
        while self.sock:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:      # Windows: "port unreachable" from an earlier send, or nothing sent yet
                break
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if (isinstance(msg, dict) and msg.get("type") == "decision"
                    and type(msg.get("id")) is int and msg.get("decision") in self.DECISIONS):
                out.append({"id": msg["id"], "decision": msg["decision"]})
        return out

    def _send(self, msg: dict):
        if not self.sock:
            return
        try:
            self.sock.sendto(json.dumps(msg).encode(), (self.cfg.udp_host, self.cfg.udp_port))
        except OSError as exc:
            log.debug("ground station send failed: %s", exc)

    def plan(self, home, waypoints, search_alt, hfov_deg, vfov_deg):
        self._send({"type": "plan", "home": list(home), "waypoints": [list(w) for w in waypoints],
                    "search_alt": search_alt, "hfov_deg": hfov_deg, "vfov_deg": vfov_deg})

    def telemetry(self, vstate, mission_state: str, wp_index: int, victims: int):
        self._send({"type": "telemetry", "lat": vstate.lat, "lon": vstate.lon,
                    "alt": round(vstate.alt_m, 1), "heading": round(vstate.heading_deg),
                    "battery": vstate.battery_pct, "mode": vstate.mode, "armed": vstate.armed,
                    "state": mission_state, "wp": wp_index, "victims": victims})

    def event(self, text: str, level: str = "info"):
        self._send({"type": "event", "time": time.strftime("%H:%M:%S"), "text": text, "level": level})

    def review(self, review_id: int, lat: float, lon: float, hits: int, frames: int, confidence: float,
               timeout_s: float, on_timeout: str, crop: str | None, view: str | None):
        self._send({"type": "review", "id": review_id, "lat": round(lat, 7), "lon": round(lon, 7),
                    "hits": hits, "frames": frames, "confidence": round(confidence, 2),
                    "timeout_s": timeout_s, "on_timeout": on_timeout, "crop": crop, "view": view})

    def review_status(self, review_id: int, status: str):
        """status: confirmed | rejected | timeout_rescue | timeout_reject | aborted"""
        self._send({"type": "review_status", "id": review_id, "status": status})

    def report(self, victim_id: int, lat: float, lon: float, detections: int, operator: str | None = None):
        record = {
            "type": "victim",
            "id": victim_id,
            "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "lat": round(lat, 7),
            "lon": round(lon, 7),
            "detections": detections,
            # who made the final call: "confirmed" by the operator, "no answer" (timeout), or None = automatic
            "operator": operator,
            "map": f"https://maps.google.com/?q={lat:.7f},{lon:.7f}",
        }
        with open(self.cfg.log_file, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(record) + "\n")
        self._send(record)
        log.warning("VICTIM #%d at %.7f, %.7f  %s", victim_id, lat, lon, record["map"])
        return record
