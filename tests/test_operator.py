"""Operator check: the drone holds over a possible person until the ground station confirms or rejects."""
import base64
import json
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from sar.config import Config, FakeVictim, ReportCfg
from sar.mission import Mission, SimClock, State
from sar.outputs import ConsoleVoice, Reporter
from sar.perception import Detection, FakeCamera, FakeDetector
from sar.snapshot import MAX_B64, make_snapshot
from sar.vehicle import SimVehicle

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "groundstation"))
import server as gcs  # noqa: E402


class FakeOperator(Reporter):
    """Reporter whose 'ground station' answers every review with a fixed decision (None = never answers)."""

    def __init__(self, cfg, answer):
        super().__init__(cfg)
        self.answer = answer
        self.reviews, self.statuses, self.victim_records = [], [], []

    def can_ask_operator(self):
        return True

    def review(self, review_id, *args, **kwargs):
        self.reviews.append(review_id)

    def poll_decisions(self):
        if self.answer and self.reviews:
            return [{"id": self.reviews[-1], "decision": self.answer}]
        return []

    def review_status(self, review_id, status):
        self.statuses.append(status)

    def report(self, *args, **kwargs):
        self.victim_records.append(super().report(*args, **kwargs))


def run_mission(tmp_path, answer, on_timeout="rescue"):
    cfg = Config()
    cfg.detector.victims = [FakeVictim(60, 20)]
    cfg.detector.false_positive_rate = 0.0
    cfg.search.length_m = cfg.search.width_m = 100
    cfg.operator.enabled = True
    cfg.operator.on_timeout = on_timeout
    cfg.report.log_file = str(tmp_path / "victims.jsonl")
    clock = SimClock()
    vehicle = SimVehicle(clock, speed_m_s=cfg.search.speed_m_s)
    reporter = FakeOperator(cfg.report, answer)
    m = Mission(cfg, vehicle, FakeCamera(), FakeDetector(cfg.detector, cfg.camera, vehicle),
                ConsoleVoice(cfg.voice), reporter, clock)
    m.run()
    return m, reporter


def test_operator_confirms(tmp_path):
    m, rep = run_mission(tmp_path, "confirm")
    assert len(m.victims) == 1
    assert rep.statuses == ["confirmed"]
    assert rep.victim_records[0]["operator"] == "confirmed"
    assert m.state == State.DONE and m.abort_reason is None


def test_operator_rejects(tmp_path):
    m, rep = run_mission(tmp_path, "reject")
    assert m.victims == []
    assert rep.reviews and set(rep.statuses) == {"rejected"}
    assert m.false_alarms


def test_no_answer_defaults_to_rescue(tmp_path):
    m, rep = run_mission(tmp_path, None)
    assert len(m.victims) == 1
    assert rep.statuses == ["timeout_rescue"]
    assert rep.victim_records[0]["operator"] == "no answer"


def test_no_answer_can_default_to_reject(tmp_path):
    m, rep = run_mission(tmp_path, None, on_timeout="reject")
    assert m.victims == []
    assert set(rep.statuses) == {"timeout_reject"}


def test_review_is_resent_until_answered(tmp_path):
    _, rep = run_mission(tmp_path, None)
    cfg = Config().operator
    assert len(rep.reviews) >= int(cfg.timeout_s / cfg.resend_s) - 1   # repeated, same id
    assert set(rep.reviews) == {1}


def test_snapshot_fits_one_datagram():
    np = pytest.importorskip("numpy")
    cv2 = pytest.importorskip("cv2")
    frame = np.random.default_rng(0).integers(0, 255, (600, 800, 3), dtype=np.uint8)   # worst case: noise
    crop, view = make_snapshot(frame, Detection(0.8, 0.95, 0.05, 0.05, 0.12))      # near a corner
    for b64 in (crop, view):
        assert b64 and len(b64) <= MAX_B64
        img = cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), cv2.IMREAD_COLOR)
        assert img is not None and min(img.shape[:2]) > 100
    assert make_snapshot(None, Detection(0.8, 0.5, 0.5)) == (None, None)


# ------------------------------------------------------------------ ground station round trip
def _free_port(kind):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _post(port, body, ctype="application/json", origin=None):
    req = urllib.request.Request(f"http://127.0.0.1:{port}/decision", data=json.dumps(body).encode(),
                                 headers={"Content-Type": ctype, **({"Origin": origin} if origin else {})})
    try:
        with urllib.request.urlopen(req) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def _wait(fn, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        out = fn()
        if out:
            return out
        time.sleep(0.02)
    return fn()


def test_decision_round_trip_through_ground_station(tmp_path):
    hub = gcs.Hub(tmp_path / "v.jsonl")
    udp_port, http_port = _free_port(socket.SOCK_DGRAM), _free_port(socket.SOCK_STREAM)
    threading.Thread(target=gcs.udp_listener, args=(hub, "127.0.0.1", udp_port), daemon=True).start()
    httpd = ThreadingHTTPServer(("127.0.0.1", http_port), gcs.make_handler(hub))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        drone = Reporter(ReportCfg(log_file=str(tmp_path / "d.jsonl"), udp_host="127.0.0.1", udp_port=udp_port))
        time.sleep(0.2)
        assert _post(http_port, {"id": 1, "decision": "confirm"}) == 404          # nothing to review yet

        drone.review(1, 30.6, -96.3, 5, 10, 0.71, 30, "rescue", "QUJD", None)
        assert _wait(lambda: hub.snapshot()["reviews"])[0]["status"] == "pending"

        assert _post(http_port, {"id": 1, "decision": "maybe"}) == 400
        assert _post(http_port, {"id": True, "decision": "confirm"}) == 400
        assert _post(http_port, {"id": 1, "decision": "confirm"}, ctype="text/plain") == 415
        assert _post(http_port, {"id": 1, "decision": "confirm"}, origin="http://evil.example") == 403
        assert drone.poll_decisions() == []

        assert _post(http_port, {"id": 1, "decision": "confirm"}) == 200
        assert _wait(drone.poll_decisions) == [{"id": 1, "decision": "confirm"}]

        # decision lost? the drone repeats the review and the ground station answers again
        drone.review(1, 30.6, -96.3, 5, 10, 0.71, 30, "rescue", "QUJD", None)
        assert _wait(drone.poll_decisions) == [{"id": 1, "decision": "confirm"}]

        drone.review_status(1, "confirmed")
        assert _wait(lambda: hub.snapshot()["reviews"][0]["status"] == "confirmed")
        assert _post(http_port, {"id": 1, "decision": "reject"}) == 409           # closed: too late
    finally:
        httpd.shutdown()
