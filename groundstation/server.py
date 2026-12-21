"""SAR drone ground station.

Listens for JSON messages from the drone over UDP and shows them live on a map in the browser.

  python groundstation/server.py                 # UDP 5005 in, http://127.0.0.1:8080 out
  python groundstation/server.py --udp-port 5005 --http-port 8080 --bind-http 0.0.0.0

Messages (one JSON object per UDP datagram, field "type"):
  plan       home, waypoints, search_alt, hfov_deg, vfov_deg     (once at mission start)
  telemetry  lat, lon, alt, heading, battery, mode, armed, state  (~1 Hz)
  event      time, text, level                                   (state changes, aborts, ...)
  victim     id, lat, lon, detections, time, map                 (confirmed person)

Browser API:
  GET /         map page
  GET /events   Server-Sent Events stream (first message is a full snapshot)
  GET /state    current snapshot as JSON
"""
from __future__ import annotations

import argparse
import json
import logging
import queue
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

STATIC = Path(__file__).parent / "static"
MAX_EVENTS = 200
MAX_TRAIL = 3000

log = logging.getLogger("gcs")


class Hub:
    """Holds the current picture and fans out every message to connected browsers."""

    def __init__(self, victims_file: Path):
        self.lock = threading.Lock()
        self.clients: list[queue.Queue] = []
        self.victims_file = victims_file
        self.state = {"plan": None, "telemetry": None, "trail": [], "victims": {}, "events": [],
                      "last_seen": None}

    def snapshot(self) -> dict:
        with self.lock:
            s = dict(self.state)
            s["victims"] = list(self.state["victims"].values())
            s["trail"] = list(self.state["trail"])
            s["events"] = list(self.state["events"])
            return s

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=1000)
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def publish(self, msg: dict):
        kind = msg.get("type")
        with self.lock:
            self.state["last_seen"] = time.time()
            if kind == "plan":
                self.state.update(plan=msg, trail=[], victims={}, events=[])
            elif kind == "telemetry":
                self.state["telemetry"] = msg
                trail = self.state["trail"]
                trail.append([msg["lat"], msg["lon"]])
                del trail[:-MAX_TRAIL]
            elif kind == "event":
                self.state["events"].append(msg)
                del self.state["events"][:-MAX_EVENTS]
            elif kind == "victim":
                is_new = msg["id"] not in self.state["victims"]
                self.state["victims"][msg["id"]] = msg
                if is_new:
                    with open(self.victims_file, "a", encoding="utf-8") as fh:
                        fh.write(json.dumps(msg) + "\n")
                    log.warning("VICTIM #%s at %.7f, %.7f", msg["id"], msg["lat"], msg["lon"])
            else:
                return
            clients = list(self.clients)
        for q in clients:
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass  # slow browser: it will resync from the next snapshot on reconnect


def udp_listener(hub: Hub, host: str, port: int):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    log.info("listening for drone on udp %s:%d", host, port)
    while True:
        data, addr = sock.recvfrom(65535)
        try:
            msg = json.loads(data)
        except ValueError:
            log.debug("ignored non-JSON datagram from %s", addr)
            continue
        if isinstance(msg, dict):
            hub.publish(msg)


def make_handler(hub: Hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            log.debug("http: " + fmt, *args)

        def _send(self, code, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                self._send(200, (STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif path == "/state":
                self._send(200, json.dumps(hub.snapshot()).encode(), "application/json")
            elif path == "/events":
                self._events()
            else:
                self._send(404, b"not found", "text/plain")

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = hub.subscribe()
            try:
                self._write_event("snapshot", hub.snapshot())
                while True:
                    try:
                        msg = q.get(timeout=10)
                        self._write_event(msg.get("type", "message"), msg)
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                hub.unsubscribe(q)

        def _write_event(self, name, data):
            self.wfile.write(f"event: {name}\ndata: {json.dumps(data)}\n\n".encode())
            self.wfile.flush()

    return Handler


def main():
    ap = argparse.ArgumentParser(description="SAR drone ground station")
    ap.add_argument("--udp-host", default="0.0.0.0", help="interface to receive drone messages on")
    ap.add_argument("--udp-port", type=int, default=5005)
    ap.add_argument("--bind-http", default="127.0.0.1", help="0.0.0.0 to view the map from other devices")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--victims-file", default="gcs_victims.jsonl")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s",
                        datefmt="%H:%M:%S")

    hub = Hub(Path(args.victims_file))
    threading.Thread(target=udp_listener, args=(hub, args.udp_host, args.udp_port), daemon=True).start()
    server = ThreadingHTTPServer((args.bind_http, args.http_port), make_handler(hub))
    server.daemon_threads = True
    log.info("ground station: http://%s:%d", "127.0.0.1" if args.bind_http == "0.0.0.0" else args.bind_http,
             args.http_port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
