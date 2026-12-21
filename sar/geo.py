"""Geometry helpers: GPS offsets, distances, search patterns, camera footprint.

Conventions
-----------
* Local offsets are (north_m, east_m) in metres.
* Camera points straight down. Image top = drone's forward direction.
  Normalised image coords: cx in [0, 1] left -> right, cy in [0, 1] top -> bottom.
"""
from __future__ import annotations

import math

EARTH_RADIUS_M = 6_378_137.0


def offset_to_latlon(lat: float, lon: float, north_m: float, east_m: float) -> tuple[float, float]:
    """Move (lat, lon) by a local north/east offset (flat-earth, fine for < a few km)."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def latlon_to_offset(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    """Local (north_m, east_m) of (lat, lon) relative to (lat0, lon0)."""
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    east = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    return north, east


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Horizontal distance between two GPS points in metres."""
    n, e = latlon_to_offset(lat1, lon1, lat2, lon2)
    return math.hypot(n, e)


def lawnmower(length_m: float, width_m: float, spacing_m: float) -> list[tuple[float, float]]:
    """Back-and-forth search pattern starting at (0, 0).

    Lanes run north for `length_m`, stepping east by `spacing_m` until `width_m` is covered.
    Returns a list of (north_m, east_m) waypoints.
    """
    if spacing_m <= 0:
        raise ValueError("spacing_m must be > 0")
    lanes = int(math.ceil(width_m / spacing_m - 1e-9)) + 1   # last lane sits on the far edge
    points: list[tuple[float, float]] = []
    for i in range(lanes):
        east = min(i * spacing_m, width_m)
        if i % 2 == 0:
            points += [(0.0, east), (length_m, east)]
        else:
            points += [(length_m, east), (0.0, east)]
    return points


def footprint_m(alt_m: float, hfov_deg: float, vfov_deg: float) -> tuple[float, float]:
    """Ground width and height (metres) seen by a downward camera at `alt_m`."""
    w = 2 * alt_m * math.tan(math.radians(hfov_deg) / 2)
    h = 2 * alt_m * math.tan(math.radians(vfov_deg) / 2)
    return w, h


def image_to_ground_offset(cx: float, cy: float, alt_m: float, heading_deg: float,
                           hfov_deg: float, vfov_deg: float) -> tuple[float, float]:
    """Image point (normalised) -> ground (north_m, east_m) offset from the drone."""
    w, h = footprint_m(alt_m, hfov_deg, vfov_deg)
    fwd = (0.5 - cy) * h
    right = (cx - 0.5) * w
    hdg = math.radians(heading_deg)
    north = fwd * math.cos(hdg) - right * math.sin(hdg)
    east = fwd * math.sin(hdg) + right * math.cos(hdg)
    return north, east


def ground_offset_to_image(north_m: float, east_m: float, alt_m: float, heading_deg: float,
                           hfov_deg: float, vfov_deg: float) -> tuple[float, float]:
    """Inverse of image_to_ground_offset. Result may be outside [0, 1] if not in view."""
    w, h = footprint_m(alt_m, hfov_deg, vfov_deg)
    hdg = math.radians(heading_deg)
    fwd = north_m * math.cos(hdg) + east_m * math.sin(hdg)
    right = -north_m * math.sin(hdg) + east_m * math.cos(hdg)
    return 0.5 + right / w, 0.5 - fwd / h
