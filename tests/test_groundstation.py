import json
import socket
import sys
import threading
import time
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "groundstation"))
import server as gcs  # noqa: E402


def test_hub_tracks_plan_telemetry_and_victims(tmp_path):
    hub = gcs.Hub(tmp_path / "v.jsonl")
    q = hub.subscribe()
    hub.publish({"type": "plan", "home": [1, 2], "waypoints": [[1, 2]], "search_alt": 30,
                 "hfov_deg": 66, "vfov_deg": 52})
    hub.publish({"type": "telemetry", "lat": 1.0, "lon": 2.0, "alt": 30})
    hub.publish({"type": "victim", "id": 1, "lat": 1.1, "lon": 2.1, "detections": 4})
    hub.publish({"type": "victim", "id": 1, "lat": 1.1, "lon": 2.1, "detections": 4})  # duplicate
    hub.publish({"type": "bogus"})

    snap = hub.snapshot()
    assert snap["plan"]["search_alt"] == 30
    assert snap["trail"] == [[1.0, 2.0]]
    assert len(snap["victims"]) == 1
    assert len((tmp_path / "v.jsonl").read_text().splitlines()) == 1   # logged once
    assert q.qsize() == 4                                               # bogus not forwarded


def test_new_plan_resets_mission_picture(tmp_path):
    hub = gcs.Hub(tmp_path / "v.jsonl")
    hub.publish({"type": "victim", "id": 1, "lat": 1, "lon": 2, "detections": 3})
    hub.publish({"type": "plan", "home": [0, 0], "waypoints": [], "search_alt": 30,
                 "hfov_deg": 66, "vfov_deg": 52})
    assert hub.snapshot()["victims"] == []


def _free_port(kind):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def test_udp_to_http_end_to_end(tmp_path):
    hub = gcs.Hub(tmp_path / "v.jsonl")
    udp_port, http_port = _free_port(socket.SOCK_DGRAM), _free_port(socket.SOCK_STREAM)
    threading.Thread(target=gcs.udp_listener, args=(hub, "127.0.0.1", udp_port), daemon=True).start()
    httpd = ThreadingHTTPServer(("127.0.0.1", http_port), gcs.make_handler(hub))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        time.sleep(0.2)
        tx.sendto(b"not json", ("127.0.0.1", udp_port))
        tx.sendto(json.dumps({"type": "victim", "id": 7, "lat": 30.6, "lon": -96.3,
                              "detections": 5}).encode(), ("127.0.0.1", udp_port))
        for _ in range(50):
            state = json.load(urllib.request.urlopen(f"http://127.0.0.1:{http_port}/state"))
            if state["victims"]:
                break
            time.sleep(0.05)
        assert state["victims"][0]["id"] == 7
        page = urllib.request.urlopen(f"http://127.0.0.1:{http_port}/").read()
        assert b"Ground Station" in page
    finally:
        httpd.shutdown()
