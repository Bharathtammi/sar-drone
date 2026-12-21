"""How small can a person be in the image and still be detected?

Runs a YOLO model on the VisDrone2019-DET-val set (real drone images, every person labelled)
and reports recall binned by the person's size *in the model's input pixels*.
That size is what we can control on the drone via altitude, camera resolution and lens.

  python tools/eval_person_detection.py --data C:/path/VisDrone2019-DET-val --model yolov8n.pt --imgsz 640
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

PERSON_CLASSES = {1, 2}         # VisDrone: 1 pedestrian, 2 people (sitting, lying, etc.)
BINS = [0, 8, 12, 16, 24, 32, 48, 64, 10_000]


def load_people(ann_file: Path) -> np.ndarray:
    boxes = []
    for line in ann_file.read_text().strip().splitlines():
        x, y, w, h, _score, cls, _trunc, occ = (int(v) for v in line.split(",")[:8])
        if cls in PERSON_CLASSES and occ < 2 and w > 0 and h > 0:   # skip heavily occluded
            boxes.append((x, y, x + w, y + h))
    return np.array(boxes, dtype=float).reshape(-1, 4)


def iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Pairwise IoU, a: (N,4), b: (M,4) -> (N,M)."""
    x1 = np.maximum(a[:, None, 0], b[None, :, 0])
    y1 = np.maximum(a[:, None, 1], b[None, :, 1])
    x2 = np.minimum(a[:, None, 2], b[None, :, 2])
    y2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area_a = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    area_b = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / (area_a[:, None] + area_b[None, :] - inter + 1e-9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="VisDrone2019-DET-val folder")
    ap.add_argument("--model", default="yolov8n.pt")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.3, help="match threshold (low: boxes are tiny)")
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()

    from ultralytics import YOLO
    model = YOLO(args.model)
    data = Path(args.data)
    images = sorted((data / "images").glob("*.jpg"))
    if args.limit:
        images = images[: args.limit]

    found = np.zeros(len(BINS) - 1)
    total = np.zeros(len(BINS) - 1)
    tp = fp = 0
    times = []
    for img_path in images:
        gt = load_people(data / "annotations" / (img_path.stem + ".txt"))
        res = model(str(img_path), imgsz=args.imgsz, conf=args.conf, classes=[0], verbose=False)[0]
        times.append(res.speed["inference"])
        h, w = res.orig_shape
        scale = args.imgsz / max(h, w)          # native px -> model-input px
        pred = res.boxes.xyxy.cpu().numpy() if len(res.boxes) else np.zeros((0, 4))

        matched_gt = np.zeros(len(gt), bool)
        if len(gt) and len(pred):
            m = iou(pred, gt)
            for p in np.argsort(-res.boxes.conf.cpu().numpy()):
                g = int(np.argmax(np.where(matched_gt, -1, m[p])))
                if m[p, g] >= args.iou and not matched_gt[g]:
                    matched_gt[g] = True
                    tp += 1
                else:
                    fp += 1
        else:
            fp += len(pred)

        size = np.maximum(gt[:, 2] - gt[:, 0], gt[:, 3] - gt[:, 1]) * scale if len(gt) else np.zeros(0)
        idx = np.digitize(size, BINS) - 1
        for i, ok in zip(idx, matched_gt):
            total[i] += 1
            found[i] += ok

    print(f"\nmodel={args.model} imgsz={args.imgsz} images={len(images)} "
          f"avg inference {np.mean(times):.0f} ms/img (this PC, CPU)")
    print(f"overall recall {found.sum() / total.sum():.0%}  precision {tp / max(tp + fp, 1):.0%}")
    print(f"{'person size (px, longest side)':>32} {'people':>7} {'recall':>7}")
    for i in range(len(BINS) - 1):
        hi = "+" if BINS[i + 1] >= 10_000 else f"-{BINS[i + 1]}"
        if total[i]:
            print(f"{f'{BINS[i]}{hi}':>32} {int(total[i]):>7} {found[i] / total[i]:>7.0%}")


if __name__ == "__main__":
    main()
