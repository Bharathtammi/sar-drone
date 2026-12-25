"""Entry point.

  python run_mission.py                          # built-in simulator, instant
  python run_mission.py -c config/sitl.yaml      # ArduPilot SITL / real Pixhawk, real time
"""
from __future__ import annotations

import argparse
import logging
import json
import sys

from sar.config import load_config
from sar.mission import Mission, RealClock, SimClock
from sar.outputs import Reporter, make_voice
from sar.perception import FakeCamera, FakeDetector, StreamCamera, YoloDetector
from sar.vehicle import MavlinkVehicle, SimVehicle


def build(cfg, sim_speed=None):
    if cfg.vehicle.type == "sim":
        clock = SimClock(sim_speed)
        vehicle = SimVehicle(clock, home=tuple(cfg.vehicle.sim_home), speed_m_s=cfg.search.speed_m_s)
    else:
        clock = RealClock()
        vehicle = MavlinkVehicle(cfg.vehicle.connection, cfg.vehicle.baud, cfg.vehicle.start_trigger)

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
    ap.add_argument("--speed", type=float, default=None,
                    help="built-in sim only: run N x real time (e.g. 10) instead of instantly, "
                         "so the ground station map can follow along")
    ap.add_argument("--gcs", metavar="HOST[:PORT]",
                    help="send telemetry/victims to this ground station (overrides config)")
    ap.add_argument("--check-config", action="store_true",
                    help="validate configuration and estimate search time; never connect to hardware")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(name)s: %(message)s", datefmt="%H:%M:%S")

    cfg = load_config(args.config)
    if args.gcs:
        host, _, port = args.gcs.partition(":")
        cfg.report.udp_host = host
        if port:
            cfg.report.udp_port = int(port)
    warnings = cfg.validate()
    for w in warnings:
        logging.warning("config: %s", w)
    if args.check_config:
        print(json.dumps({
            "vehicle_type": cfg.vehicle.type,
            "camera_type": cfg.camera.type,
            "detector_type": cfg.detector.type,
            "estimated_search_time_s": round(cfg.estimated_search_time_s(), 2),
            "warnings": warnings,
            "note": "Configuration check only; no hardware connection or flight authorization.",
        }, indent=2))
        return 0

    mission = build(cfg, args.speed)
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
