"""Entry point.

  python run_mission.py                          # built-in simulator, instant
  python run_mission.py -c config/sitl.yaml      # ArduPilot SITL / real Pixhawk, real time
"""
from __future__ import annotations

import argparse
import logging
import sys

from sar.config import load_config
from sar.mission import Mission, RealClock, SimClock
from sar.outputs import Reporter, make_voice
from sar.perception import FakeCamera, FakeDetector, StreamCamera, YoloDetector
from sar.vehicle import MavlinkVehicle, SimVehicle


def build(cfg):
    if cfg.vehicle.type == "sim":
        clock = SimClock()
        vehicle = SimVehicle(clock, speed_m_s=cfg.search.speed_m_s)
    else:
        clock = RealClock()
        vehicle = MavlinkVehicle(cfg.vehicle.connection, cfg.vehicle.baud)

    if cfg.camera.type == "esp32":
        camera = StreamCamera(cfg.camera.url)
    elif cfg.camera.type == "usb":
        camera = StreamCamera(cfg.camera.device)
    else:
        camera = FakeCamera()

    detector = YoloDetector(cfg.detector) if cfg.detector.type == "yolo" \
        else FakeDetector(cfg.detector, cfg.camera, vehicle)

    return Mission(cfg, vehicle, camera, detector, make_voice(cfg.voice), Reporter(cfg.report), clock)


def main():
    ap = argparse.ArgumentParser(description="Search-and-rescue drone mission")
    ap.add_argument("-c", "--config", default="config/sim.yaml")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%H:%M:%S")

    cfg = load_config(args.config)
    for w in cfg.validate():
        logging.warning("config: %s", w)

    mission = build(cfg)
    try:
        mission.run()
    except KeyboardInterrupt:
        logging.warning("Ctrl+C: sending RTL")
        mission.v.rtl()
    finally:
        mission.camera.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
