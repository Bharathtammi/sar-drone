# Person detection: how small is too small?

Test: stock YOLOv8n (COCO, not trained on aerial images) on VisDrone2019-DET-val
(548 real drone images, ~13k labelled people). Script: `tools/eval_person_detection.py`.

Recall by person size in the image fed to the model (longest side, pixels):

| person size | recall @ imgsz 640 | recall @ imgsz 1280 |
|---|---|---|
| < 12 px  | ~0–1 % | 0 % |
| 12–16 px | 4 %  | 2 %  |
| 16–24 px | 14 % | 6 %  |
| 24–32 px | 33 % | 22 % |
| 32–48 px | 65 % | 45 % |
| 48–64 px | 82 % | 65 % |
| 64+ px   | 97 % | 85 % |

Precision ~89 %. Speed on the laptop CPU: 30 ms (640), 92 ms (1280).

**Rule of thumb for the stock model: a person must be ≥ ~35–40 px to be found reliably.**

## What the ESP32-CAM sees (OV2640, 66° HFOV, camera pointing down)

| altitude | resolution | px per metre | lying person (1.7 m) | standing, seen from above (0.5 m) |
|---|---|---|---|---|
| 50 m | 800×600 (SVGA)  | 12 | ~21 px | ~6 px  |
| 50 m | 1600×1200 (UXGA)| 25 | ~42 px | ~12 px |
| 30 m | 800×600         | 21 | ~35 px | ~10 px |
| 20 m | 800×600         | 31 | ~52 px | ~15 px |

## Conclusions
1. At 50 m with SVGA and the stock model, a lying person is found in roughly 1 frame in 5,
   a standing one essentially never. Several frames per pass help, but this is not reliable enough.
2. Biggest win: **fine-tune YOLO on aerial person data** (VisDrone train, SARD, HERIDAL).
   Aerial-trained models detect people down to ~10–15 px.
3. Other levers: search lower (~30 m), tile high-res frames (SAHI), narrower lens, thermal camera.
