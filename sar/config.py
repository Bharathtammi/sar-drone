"""Mission configuration, loaded from a YAML file (see config/mission.yaml)."""
from __future__ import annotations

from dataclasses import dataclass, field, fields, is_dataclass
from pathlib import Path
from typing import Any

import yaml


@dataclass
class VehicleCfg:
    type: str = "sim"                          # sim | mavlink
    connection: str = "udp:127.0.0.1:14550"    # SITL; on the Pi e.g. "/dev/serial0"
    baud: int = 57600
    sim_home: list[float] = field(default_factory=lambda: [30.6187, -96.3365])  # built-in sim takeoff point
    # auto:           the code switches to GUIDED and arms by itself (simulators only)
    # guided_switch:  wait until the PILOT flips the RC mode switch to GUIDED, then arm and take off
    start_trigger: str = "auto"


@dataclass
class SearchCfg:
    altitude_m: float = 30.0
    length_m: float = 200.0       # area extends north of home
    width_m: float = 200.0        # area extends east of home
    lane_spacing_m: float = 30.0
    speed_m_s: float = 5.0


@dataclass
class ConfirmCfg:
    altitude_m: float = 15.0
    min_detections: int = 3
    min_frames: int = 10            # look at least this many frames before deciding
    min_hit_ratio: float = 0.4      # a real person is seen in most frames; random false hits are not
    window_s: float = 6.0
    dedupe_radius_m: float = 15.0   # ignore detections this close to a confirmed victim (same group)
    # Ignore detections this close to a rejected false alarm. Small on purpose: false alarms recur on the
    # same object, and the replay test showed a 15 m radius blanked ~40 % of the area, hiding real people.
    false_alarm_radius_m: float = 5.0
    refine_radius_m: float = 10.0   # detections within this radius refine the victim position


@dataclass
class OperatorCfg:
    # After the automatic check passes, hold at confirm altitude and send the camera snapshot to the
    # ground station; the operator confirms or rejects it. Needs report.udp_host (else skipped).
    enabled: bool = False
    timeout_s: float = 30.0
    # No answer in time (radio lost, operator busy): "rescue" = treat as a person (missing a real person
    # costs more than a wasted hover), "reject" = treat as a false alarm.
    on_timeout: str = "rescue"
    resend_s: float = 2.0           # UDP can drop packets: repeat the request until answered


@dataclass
class HoverCfg:
    altitude_m: float = 3.5         # keep >= 3 m: rotor downwash can hurt an injured person
    duration_s: float = 20.0
    voice_repeat_s: float = 6.0


@dataclass
class SafetyCfg:
    min_battery_pct: float = 30.0
    # Pure search-pattern flying time one battery can afford, leaving room for takeoff, checking
    # detections and returning home. SITL (3.3 Ah quad) used ~70 % in ~5 min of mixed flying.
    max_search_time_s: float = 240.0
    max_altitude_m: float = 60.0
    min_hover_altitude_m: float = 1.5
    arrive_tolerance_m: float = 2.0
    alt_tolerance_m: float = 1.0


@dataclass
class CameraCfg:
    type: str = "fake"                          # fake | esp32 | usb
    url: str = "http://192.168.4.2:81/stream"   # ESP32-CAM MJPEG stream
    device: int = 0                             # USB webcam index
    hfov_deg: float = 66.0
    vfov_deg: float = 52.0


@dataclass
class FakeVictim:
    north_m: float = 0.0
    east_m: float = 0.0


@dataclass
class DetectorCfg:
    type: str = "fake"            # fake | yolo
    confidence: float = 0.5
    model: str = "yolov8n.pt"
    imgsz: int = 800              # match the camera width (SVGA 800 px) so people are not shrunk
    # fake detector only
    victims: list[FakeVictim] = field(default_factory=list)
    detect_prob: float = 0.7
    false_positive_rate: float = 0.002
    position_noise_frac: float = 0.03   # noise sigma as a fraction of altitude
    seed: int = 1


@dataclass
class VoiceCfg:
    type: str = "console"         # console | dfplayer
    port: str = "/dev/ttyUSB0"
    track: int = 1
    volume: int = 30              # 0..30
    message: str = "I'm here to rescue you. Help is on the way."


@dataclass
class ReportCfg:
    log_file: str = "victims.jsonl"
    udp_host: str = ""            # ground station IP; empty = disabled
    udp_port: int = 5005


@dataclass
class Config:
    vehicle: VehicleCfg = field(default_factory=VehicleCfg)
    search: SearchCfg = field(default_factory=SearchCfg)
    confirm: ConfirmCfg = field(default_factory=ConfirmCfg)
    operator: OperatorCfg = field(default_factory=OperatorCfg)
    hover: HoverCfg = field(default_factory=HoverCfg)
    safety: SafetyCfg = field(default_factory=SafetyCfg)
    camera: CameraCfg = field(default_factory=CameraCfg)
    detector: DetectorCfg = field(default_factory=DetectorCfg)
    voice: VoiceCfg = field(default_factory=VoiceCfg)
    report: ReportCfg = field(default_factory=ReportCfg)

    def estimated_search_time_s(self) -> float:
        """Time to fly the lawnmower pattern once (excludes takeoff, checks and RTL)."""
        import math
        from .geo import lawnmower

        pts = lawnmower(self.search.length_m, self.search.width_m, self.search.lane_spacing_m)
        length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        return length / self.search.speed_m_s

    def validate(self) -> list[str]:
        """Raise on unsafe settings; return a list of warnings."""
        from .geo import footprint_m

        s = self.safety
        for name, alt in [("search", self.search.altitude_m),
                          ("confirm", self.confirm.altitude_m),
                          ("hover", self.hover.altitude_m)]:
            if alt > s.max_altitude_m:
                raise ValueError(f"{name}.altitude_m={alt} exceeds safety.max_altitude_m={s.max_altitude_m}")
        if self.hover.altitude_m < s.min_hover_altitude_m:
            raise ValueError(f"hover.altitude_m must be >= {s.min_hover_altitude_m}")
        if not (self.hover.altitude_m < self.confirm.altitude_m < self.search.altitude_m):
            raise ValueError("altitudes must satisfy hover < confirm < search")
        if self.operator.on_timeout not in ("rescue", "reject"):
            raise ValueError("operator.on_timeout must be 'rescue' or 'reject'")

        warnings = []
        w, _ = footprint_m(self.search.altitude_m, self.camera.hfov_deg, self.camera.vfov_deg)
        if self.search.lane_spacing_m > w:
            warnings.append(f"lane_spacing_m={self.search.lane_spacing_m} > camera footprint "
                            f"{w:.0f} m: gaps between lanes will not be seen")
        est = self.estimated_search_time_s()
        if est > s.max_search_time_s:
            warnings.append(f"search pattern needs ~{est / 60:.1f} min of flying but one battery allows "
                            f"~{s.max_search_time_s / 60:.1f} min: shrink the area or split it into flights")
        if self.hover.altitude_m < 3.0:
            warnings.append("hover below 3 m: downwash/debris risk to the person")
        return warnings


def _build(cls, data: dict[str, Any] | None):
    data = data or {}
    unknown = set(data) - {f.name for f in fields(cls)}
    if unknown:
        raise ValueError(f"unknown keys for {cls.__name__}: {sorted(unknown)}")
    kwargs = {}
    for f in fields(cls):
        if f.name not in data:
            continue
        val = data[f.name]
        default = f.default_factory() if callable(f.default_factory) else f.default  # type: ignore[misc]
        if is_dataclass(default):
            val = _build(type(default), val)
        elif f.name == "victims":
            val = [_build(FakeVictim, v) for v in (val or [])]
        kwargs[f.name] = val
    return cls(**kwargs)


def load_config(path: str | Path) -> Config:
    with open(path, encoding="utf-8") as fh:
        return _build(Config, yaml.safe_load(fh))
