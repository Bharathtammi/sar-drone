"""Record the ground station during a simulated mission and save an animated GIF for the README.

Needs the ground station running (python groundstation/server.py) and:
  pip install playwright pillow && python -m playwright install chromium

  python tools/record_demo.py                       # -> docs/demo.gif
  python tools/record_demo.py --speed 5 --every 0.5 --width 960
"""
from __future__ import annotations

import argparse
import io
import subprocess
import sys
import time
from pathlib import Path

from PIL import Image
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:8080/?follow=0")
    ap.add_argument("--config", default="config/sim.yaml")
    ap.add_argument("--speed", type=float, default=5, help="simulation speed-up")
    ap.add_argument("--every", type=float, default=0.5, help="seconds between screenshots")
    ap.add_argument("--fps", type=float, default=8, help="GIF playback frames per second")
    ap.add_argument("--width", type=int, default=960, help="GIF width in pixels")
    ap.add_argument("--colors", type=int, default=128)
    ap.add_argument("--out", default="docs/demo.gif")
    ap.add_argument("--browser", default="msedge",
                    help="installed browser to drive: msedge, chrome, or '' for Playwright's Chromium")
    args = ap.parse_args()

    frames: list[Image.Image] = []
    with sync_playwright() as p:
        browser = p.chromium.launch(channel=args.browser or None)
        page = browser.new_page(viewport={"width": 1280, "height": 720}, device_scale_factor=1)
        page.goto(args.url)
        page.wait_for_timeout(2000)  # map tiles

        mission = subprocess.Popen(
            [sys.executable, "run_mission.py", "-c", args.config, "--speed", str(args.speed),
             "--gcs", "127.0.0.1"],
            cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print("recording...", end="", flush=True)
        end_at = None
        while True:
            t0 = time.monotonic()
            frames.append(Image.open(io.BytesIO(page.screenshot())).convert("RGB"))
            if end_at is None and mission.poll() is not None:
                end_at = time.monotonic() + 3          # a few seconds of the final picture
            if end_at and time.monotonic() > end_at:
                break
            time.sleep(max(0.0, args.every - (time.monotonic() - t0)))
        browser.close()
    (ROOT / "victims.jsonl").unlink(missing_ok=True)
    print(f" {len(frames)} frames")

    h = round(frames[0].height * args.width / frames[0].width)
    small = [f.resize((args.width, h), Image.LANCZOS) for f in frames]
    # Build one palette from several frames so late additions (red victim markers, trail) keep their colour.
    samples = [small[i] for i in (0, len(small) // 3, 2 * len(small) // 3, -1)]
    sheet = Image.new("RGB", (args.width * (len(samples) + 1), h))
    for i, s in enumerate(samples):
        sheet.paste(s, (i * args.width, 0))
    # Large swatches of the UI's key colours, so small markers (victims, drone) never lose them.
    ui = ["#ff3b30", "#ffffff", "#58a6ff", "#3fb950", "#e3b341", "#f85149", "#d29922", "#ffb4ab"]
    sw = h // len(ui) + 1
    for i, c in enumerate(ui):
        sheet.paste(Image.new("RGB", (args.width, sw), c), (len(samples) * args.width, i * sw))
    palette = sheet.quantize(colors=args.colors, method=Image.Quantize.MEDIANCUT)
    gif = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in small]
    durations = [round(1000 / args.fps)] * len(gif)
    durations[-1] = 3000                                # pause on the final frame
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    gif[0].save(out, save_all=True, append_images=gif[1:], duration=durations, loop=0, optimize=True)
    print(f"saved {out} ({out.stat().st_size / 1e6:.1f} MB, {len(gif)} frames)")


if __name__ == "__main__":
    main()
