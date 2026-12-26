"""Replay test: full mission over a world made of real drone photos, with the real YOLO detector.

  python tools/replay_test.py --visdrone C:/path/VisDrone2019-DET-val --model yolov8n.pt
  python tools/replay_test.py ... --gcs 127.0.0.1 --speed 5        # watch it on the ground station

Writes docs/replay/: world.jpg (truth vs found) and sample camera frames with detections.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sar import geo  # noqa: E402
from sar.config import Config  # noqa: E402
from sar.mission import Mission, SimClock, State  # noqa: E402
from sar.outputs import ConsoleVoice, Reporter  # noqa: E402
from sar.perception import YoloDetector  # noqa: E402
from sar.replay import ReplayCamera, build_world  # noqa: E402
from sar.vehicle import SimVehicle  # noqa: E402

FOUND_RADIUS_M = 5.0


class RecordingDetector:
    """Wraps the detector to count frames and keep a few annotated frames for the report."""

    def __init__(self, inner, out_dir: Path, keep=6):
        self.inner, self.out_dir, self.keep = inner, out_dir, keep
        self.frames = 0
        self.frames_with_hits = 0
        self.saved = 0
        self.seconds = 0.0

    def detect(self, frame):
        t0 = time.perf_counter()
        dets = self.inner.detect(frame)
        self.seconds += time.perf_counter() - t0
        if frame is None:
            return dets
        self.frames += 1
        if dets:
            self.frames_with_hits += 1
            if self.saved < self.keep and self.frames_with_hits % 25 == 1:
                img = frame.copy()
                for (x1, y1, x2, y2), conf in self.inner.last:
                    cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
                    cv2.putText(img, f"{conf:.2f}", (int(x1), int(y1) - 4), cv2.FONT_HERSHEY_SIMPLEX,
                                0.5, (0, 0, 255), 1)
                cv2.imwrite(str(self.out_dir / f"frame_{self.saved}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
                self.saved += 1
        return dets


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--visdrone", required=True, help="VisDrone2019-DET-val folder")
    ap.add_argument("--model", default="yolov8n.pt")
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--altitude", type=float, default=30)
    ap.add_argument("--seed", type=int, default=0, help="which photos make up the world")
    ap.add_argument("--gcs", help="ground station host to stream to")
    ap.add_argument("--speed", type=float, default=None, help="sim speed-up when watching on the gcs")
    ap.add_argument("--operator", action="store_true",
                    help="with --gcs: ask the ground station operator to confirm each person (real snapshots)")
    ap.add_argument("--out", default="docs/replay")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)-7s %(message)s")
    logging.getLogger("sar.outputs").setLevel(logging.WARNING)

    out = ROOT / args.out
    out.mkdir(parents=True, exist_ok=True)
    world = build_world(args.visdrone, seed=args.seed)
    north_m, east_m = world.size_m
    logging.info("world %.0f x %.0f m from %d photos, %d labelled people", east_m, north_m,
                 len(world.tiles), len(world.people))

    cfg = Config()
    cfg.search.altitude_m = args.altitude
    cfg.search.length_m, cfg.search.width_m = north_m, east_m
    cfg.detector.type, cfg.detector.model, cfg.detector.confidence = "yolo", args.model, args.conf
    cfg.report.log_file = str(out / "victims.jsonl")
    (out / "victims.jsonl").unlink(missing_ok=True)
    if args.gcs:
        cfg.report.udp_host = args.gcs
        cfg.operator.enabled = args.operator

    clock = SimClock(args.speed)
    home = (30.619418, -96.336448)
    vehicle = SimVehicle(clock, home=home, speed_m_s=cfg.search.speed_m_s, battery_drain_pct_s=0.0)
    camera = ReplayCamera(world, vehicle, cfg.camera.hfov_deg, cfg.camera.vfov_deg)
    detector = RecordingDetector(YoloDetector(cfg.detector), out)
    mission = Mission(cfg, vehicle, camera, detector, ConsoleVoice(cfg.voice), Reporter(cfg.report), clock)
    victims = mission.run(max_duration_s=3 * 3600)
    assert mission.state == State.DONE

    # ---- score: match reported victims to labelled people ----
    truth = world.people
    found_ne = [geo.latlon_to_offset(home[0], home[1], v.lat, v.lon) for v in victims]
    pinpointed, errors = set(), []
    false_victims = 0
    for n, e in found_ne:
        d = [math.hypot(n - tn, e - te) for tn, te in truth]
        j = min(range(len(d)), key=d.__getitem__) if d else None
        if j is not None and d[j] <= FOUND_RADIUS_M:
            pinpointed.add(j)
            errors.append(d[j])
        else:
            false_victims += 1
    # people close to a found victim (same group) count as "located": rescuers will see them there
    located = {i for i, (tn, te) in enumerate(truth)
               if any(math.hypot(tn - n, te - e) <= cfg.confirm.dedupe_radius_m for n, e in found_ne)}

    summary = {
        "model": args.model, "altitude_m": args.altitude, "conf": args.conf,
        "world_m": [round(east_m), round(north_m)], "labelled_people": len(truth),
        "victims_reported": len(victims), "people_pinpointed_5m": len(pinpointed),
        "people_located_within_15m": len(located), "false_victims": false_victims,
        "false_alarms_rejected": len(mission.false_alarms),
        "median_position_error_m": round(sorted(errors)[len(errors) // 2], 2) if errors else None,
        "frames": detector.frames, "frames_with_detections": detector.frames_with_hits,
        "detector_ms_per_frame": round(1000 * detector.seconds / max(detector.frames, 1)),
        "mission_time_min": round(clock.now() / 60, 1),
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))

    # ---- picture: world with truth (green) and reported victims (red) ----
    img = world.image.copy()
    H = img.shape[0]
    to_px = lambda n, e: (int(e / world.gsd), int(H - n / world.gsd))  # noqa: E731
    for i, (n, e) in enumerate(truth):
        cv2.circle(img, to_px(n, e), 22, (0, 255, 0) if i in located else (0, 200, 255), 4)
    for k, (n, e) in enumerate(found_ne):
        cv2.drawMarker(img, to_px(n, e), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 60, 6)
        cv2.putText(img, str(k + 1), (to_px(n, e)[0] + 30, to_px(n, e)[1]), cv2.FONT_HERSHEY_SIMPLEX,
                    2, (0, 0, 255), 4)
    pts = [to_px(*geo.latlon_to_offset(home[0], home[1], *wp)) for wp in mission.waypoints]
    cv2.polylines(img, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, (255, 200, 0), 3)
    small = cv2.resize(img, None, fx=0.3, fy=0.3, interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(out / "world.jpg"), small, [cv2.IMWRITE_JPEG_QUALITY, 80])

    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
