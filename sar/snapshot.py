"""Small JPEG snapshots of a detection for the ground-station operator.

Everything has to fit in ONE UDP datagram (max ~65 KB, base64 adds a third), so two images are sent:
  crop   native-resolution patch around the detection: at 15 m a person is only ~20 x 70 px,
         shrinking the whole frame would make them unrecognisable
  view   the whole frame, downscaled, with the box drawn: where in the scene it is
Without OpenCV or without a camera frame (fake camera) both are None.
"""
from __future__ import annotations

import base64

MAX_B64 = 24_000          # per image; two images + JSON stay well below the 65 507-byte UDP limit
CROP_PX = 200
VIEW_W = 400


def _encode(img, max_b64: int) -> str | None:
    import cv2
    for quality in (80, 65, 50, 35, 25):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            b64 = base64.b64encode(buf.tobytes()).decode("ascii")
            if len(b64) <= max_b64:
                return b64
    return None


def make_snapshot(frame, det) -> tuple[str | None, str | None]:
    """Return (crop_b64, view_b64) JPEGs for `det` (a perception.Detection) in `frame` (BGR array)."""
    if frame is None or det is None:
        return None, None
    try:
        import cv2
    except ImportError:
        return None, None

    h, w = frame.shape[:2]
    cx, cy = int(det.cx * w), int(det.cy * h)
    bw, bh = max(int(det.w * w), 24), max(int(det.h * h), 24)
    x1, y1, x2, y2 = cx - bw // 2, cy - bh // 2, cx + bw // 2, cy + bh // 2

    half = max(CROP_PX, int(1.5 * max(bw, bh))) // 2
    cx0 = min(max(cx - half, 0), max(w - 2 * half, 0))
    cy0 = min(max(cy - half, 0), max(h - 2 * half, 0))
    crop = frame[cy0:cy0 + 2 * half, cx0:cx0 + 2 * half]
    if crop.shape[0] > CROP_PX * 2:     # very large box (low altitude): keep the datagram small
        crop = cv2.resize(crop, (CROP_PX * 2, CROP_PX * 2), interpolation=cv2.INTER_AREA)

    scale = VIEW_W / w
    view = cv2.resize(frame, (VIEW_W, int(h * scale)), interpolation=cv2.INTER_AREA)
    cv2.rectangle(view, (int(x1 * scale) - 3, int(y1 * scale) - 3), (int(x2 * scale) + 3, int(y2 * scale) + 3),
                  (48, 59, 255), 2)
    return _encode(crop, MAX_B64), _encode(view, MAX_B64)
