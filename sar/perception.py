"""Cameras and person detectors.

Cameras:   FakeCamera, StreamCamera (ESP32-CAM MJPEG over Wi-Fi, or a USB webcam)
Detectors: FakeDetector (simulated victims), YoloDetector (real person detection)
"""
from __future__ import annotations

import logging
import random
import threading
from dataclasses import dataclass

from . import geo

log = logging.getLogger(__name__)


@dataclass
class Detection:
    confidence: float
    cx: float   # normalised bbox centre, 0..1 left->right
    cy: float   # normalised bbox centre, 0..1 top->bottom
    w: float = 0.0   # normalised bbox size (0 = unknown, e.g. fake detector)
    h: float = 0.0


# ---------------------------------------------------------------- cameras
class FakeCamera:
    def read(self):
        return None

    def close(self):
        pass


class StreamCamera:
    """Reads frames on a background thread and keeps only the newest one.

    Without this, OpenCV buffers the stream and detections lag seconds behind the drone.
    `source` is an MJPEG URL (ESP32-CAM, e.g. http://192.168.4.2:81/stream) or a device index.
    """

    def __init__(self, source):
        import cv2
        self.cap = cv2.VideoCapture(source)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {source!r}")
        self._frame = None
        self._lock = threading.Lock()
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if ok:
                with self._lock:
                    self._frame = frame

    def read(self):
        with self._lock:
            return self._frame

    def close(self):
        self._running = False
        self.cap.release()


# ---------------------------------------------------------------- detectors
class FakeDetector:
    """Pretends to see the configured victims whenever they are inside the camera footprint."""

    def __init__(self, cfg, camera_cfg, vehicle):
        self.cfg = cfg
        self.cam = camera_cfg
        self.vehicle = vehicle
        self.rng = random.Random(cfg.seed)

    def detect(self, frame) -> list[Detection]:
        s = self.vehicle.state
        home = self.vehicle.home
        if home is None or s.alt_m < 1.0:
            return []
        out = []
        dn, de = geo.latlon_to_offset(home[0], home[1], s.lat, s.lon)
        sigma = self.cfg.position_noise_frac * s.alt_m
        for v in self.cfg.victims:
            n = v.north_m - dn + self.rng.gauss(0, sigma)
            e = v.east_m - de + self.rng.gauss(0, sigma)
            cx, cy = geo.ground_offset_to_image(n, e, s.alt_m, s.heading_deg,
                                                self.cam.hfov_deg, self.cam.vfov_deg)
            if 0 <= cx <= 1 and 0 <= cy <= 1 and self.rng.random() < self.cfg.detect_prob:
                out.append(Detection(self.rng.uniform(0.55, 0.95), cx, cy))
        if self.rng.random() < self.cfg.false_positive_rate:
            out.append(Detection(self.rng.uniform(0.5, 0.7), self.rng.random(), self.rng.random()))
        return out


class YoloDetector:
    """Person detection with Ultralytics YOLO (COCO class 0 = person)."""

    def __init__(self, cfg):
        from ultralytics import YOLO
        self.model = YOLO(cfg.model)
        self.conf = cfg.confidence
        self.imgsz = cfg.imgsz
        self.classes = None if getattr(self.model, "names", {}) == {0: "person"} else [0]
        self.last = []   # detections of the last frame, for debugging / visualisation

    def detect(self, frame) -> list[Detection]:
        if frame is None:
            return []
        h, w = frame.shape[:2]
        result = self.model(frame, imgsz=self.imgsz, classes=self.classes, conf=self.conf, verbose=False)[0]
        out = []
        for box in result.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            out.append(Detection(float(box.conf[0]), (x1 + x2) / 2 / w, (y1 + y2) / 2 / h,
                                 (x2 - x1) / w, (y2 - y1) / h))
        self.last = [(b.xyxy[0].tolist(), float(b.conf[0])) for b in result.boxes]
        return out
