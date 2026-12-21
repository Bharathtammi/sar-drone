"""Replay test: fly the simulated drone over a world stitched from real, labelled drone photos.

The world is a mosaic of VisDrone images, each rescaled to a common ground resolution using cars
(~4.5 m long) as the ruler. Every labelled person becomes a ground-truth victim. ReplayCamera renders
what a downward ESP32-CAM (OV2640) would see from the drone's current position, altitude and heading,
including JPEG compression and sensor noise, so the real detector runs on realistic frames.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

CAR_LENGTH_M = 4.5
PERSON_CLASSES = (1, 2)   # VisDrone pedestrian, people
CAR_CLASS = 4


@dataclass
class World:
    image: np.ndarray                       # BGR, row 0 = north edge
    gsd: float                              # metres per pixel
    people: list[tuple[float, float]]       # (north_m, east_m) relative to the south-west corner
    tiles: list[str]

    @property
    def size_m(self) -> tuple[float, float]:
        h, w = self.image.shape[:2]
        return h * self.gsd, w * self.gsd   # (north extent, east extent)


def _load_ann(path: Path) -> np.ndarray:
    rows = [[int(v) for v in line.split(",")[:8]] for line in path.read_text().strip().splitlines()]
    return np.array(rows).reshape(-1, 8)


def build_world(visdrone_dir: str | Path, cols: int = 3, rows: int = 4, tile_m=(40.0, 30.0),
                gsd: float = 0.04, max_native_gsd: float = 0.06, people_range=(1, 8),
                seed: int = 0) -> World:
    """Stitch cols x rows tiles of tile_m (east, north) metres into one world image."""
    d = Path(visdrone_dir)
    tile_w_m, tile_h_m = tile_m
    candidates = []
    for ann_file in sorted((d / "annotations").glob("*.txt")):
        a = _load_ann(ann_file)
        cars = a[(a[:, 5] == CAR_CLASS) & (a[:, 7] == 0)]
        if len(cars) < 3:
            continue
        native = CAR_LENGTH_M / np.median(np.maximum(cars[:, 2], cars[:, 3]))
        img_path = d / "images" / f"{ann_file.stem}.jpg"
        h, w = cv2.imread(str(img_path), cv2.IMREAD_REDUCED_GRAYSCALE_8).shape
        w, h = w * 8, h * 8
        people = a[np.isin(a[:, 5], PERSON_CLASSES) & (a[:, 7] < 2)]
        if (native <= max_native_gsd and w * native >= tile_w_m and h * native >= tile_h_m
                and people_range[0] <= len(people) <= people_range[1]):
            candidates.append((ann_file.stem, native))
    if len(candidates) < cols * rows:
        raise RuntimeError(f"only {len(candidates)} usable images, need {cols * rows}")
    random.Random(seed).shuffle(candidates)
    chosen = candidates[: cols * rows]

    tw, th = round(tile_w_m / gsd), round(tile_h_m / gsd)
    world = np.zeros((rows * th, cols * tw, 3), np.uint8)
    people_ne: list[tuple[float, float]] = []
    for i, (stem, native) in enumerate(chosen):
        r, c = divmod(i, cols)
        img = cv2.imread(str(d / "images" / f"{stem}.jpg"))
        s = native / gsd
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC if s > 1 else cv2.INTER_AREA)
        y0, x0 = (img.shape[0] - th) // 2, (img.shape[1] - tw) // 2      # centre crop
        world[r * th:(r + 1) * th, c * tw:(c + 1) * tw] = img[y0:y0 + th, x0:x0 + tw]
        for x, y, bw, bh, _s, cls, _t, occ in _load_ann(d / "annotations" / f"{stem}.txt"):
            if cls not in PERSON_CLASSES or occ >= 2:
                continue
            px, py = (x + bw / 2) * s - x0, (y + bh / 2) * s - y0
            if 0 <= px < tw and 0 <= py < th:
                wx, wy = c * tw + px, r * th + py
                people_ne.append(((world.shape[0] - wy) * gsd, wx * gsd))
    return World(world, gsd, people_ne, [s for s, _ in chosen])


class ReplayCamera:
    """Renders the drone's downward camera view out of the world image."""

    def __init__(self, world: World, vehicle, hfov_deg: float, vfov_deg: float,
                 size=(800, 600), jpeg_quality: int = 60, noise_sigma: float = 4.0, seed: int = 0):
        self.world = world
        self.v = vehicle
        self.hfov, self.vfov = hfov_deg, vfov_deg
        self.size = size
        self.jpeg_quality = jpeg_quality
        self.noise_sigma = noise_sigma
        self.rng = np.random.default_rng(seed)

    def view_matrix(self, north_m, east_m, alt_m, heading_deg) -> np.ndarray:
        """Affine map from output pixel (u, v) to world pixel (x, y). Matches sar.geo conventions."""
        W, H = self.size
        g = self.world.gsd
        Hpx = self.world.image.shape[0]
        fw = 2 * alt_m * math.tan(math.radians(self.hfov) / 2)
        fh = 2 * alt_m * math.tan(math.radians(self.vfov) / 2)
        c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
        return np.array([
            [c * fw / W / g, -s * fh / H / g, (east_m + s * fh / 2 - c * fw / 2) / g],
            [s * fw / W / g, c * fh / H / g, Hpx - (north_m + c * fh / 2 + s * fw / 2) / g],
        ], np.float64)

    def render(self, north_m, east_m, alt_m, heading_deg) -> np.ndarray:
        M = self.view_matrix(north_m, east_m, alt_m, heading_deg)
        # pre-blur when the camera sees coarser than the world, to avoid aliasing (sensor does this optically)
        cam_gsd = 2 * alt_m * math.tan(math.radians(self.hfov) / 2) / self.size[0]
        src = self.world.image
        ratio = cam_gsd / self.world.gsd
        if ratio > 1.5:
            src = cv2.GaussianBlur(src, (0, 0), sigmaX=0.5 * ratio)
        frame = cv2.warpAffine(src, M, self.size, flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=(90, 110, 90))
        if self.noise_sigma:
            frame = np.clip(frame + self.rng.normal(0, self.noise_sigma, frame.shape), 0, 255).astype(np.uint8)
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)

    def read(self):
        from . import geo
        s = self.v.state
        if self.v.home is None or s.alt_m < 1.0:
            return None
        n, e = geo.latlon_to_offset(self.v.home[0], self.v.home[1], s.lat, s.lon)
        return self.render(n, e, s.alt_m, s.heading_deg)

    def close(self):
        pass
