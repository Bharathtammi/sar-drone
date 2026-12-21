import math
from pathlib import Path

import pytest

from sar import geo
from sar.config import Config, FakeVictim, load_config
from sar.mission import Mission, SimClock, State
from sar.outputs import ConsoleVoice, Reporter
from sar.perception import FakeCamera, FakeDetector
from sar.vehicle import SimVehicle

ROOT = Path(__file__).resolve().parents[1]


def test_offset_roundtrip():
    lat, lon = geo.offset_to_latlon(30.0, -96.0, 120.0, -45.0)
    n, e = geo.latlon_to_offset(30.0, -96.0, lat, lon)
    assert n == pytest.approx(120.0, abs=0.01)
    assert e == pytest.approx(-45.0, abs=0.01)


@pytest.mark.parametrize("heading", [0, 37, 90, 200])
def test_image_ground_roundtrip(heading):
    n, e = geo.image_to_ground_offset(0.8, 0.3, 50, heading, 66, 52)
    cx, cy = geo.ground_offset_to_image(n, e, 50, heading, 66, 52)
    assert (cx, cy) == pytest.approx((0.8, 0.3))


def test_image_centre_is_below_drone():
    assert geo.image_to_ground_offset(0.5, 0.5, 50, 123, 66, 52) == pytest.approx((0, 0))


def test_lawnmower_covers_area():
    pts = geo.lawnmower(200, 100, 40)
    assert pts[0] == (0.0, 0.0)
    assert max(p[1] for p in pts) == 100
    assert max(p[0] for p in pts) == 200


def test_config_rejects_unsafe_altitudes():
    cfg = Config()
    cfg.search.altitude_m = 120
    with pytest.raises(ValueError):
        cfg.validate()
    cfg = Config()
    cfg.hover.altitude_m = 0.5
    with pytest.raises(ValueError):
        cfg.validate()


def test_warns_when_search_exceeds_battery():
    cfg = Config()
    cfg.search.length_m = cfg.search.width_m = 200     # ~1.9 km of lanes -> ~6 min at 5 m/s
    assert any("battery" in w for w in cfg.validate())
    cfg.search.length_m = cfg.search.width_m = 100
    assert not any("battery" in w for w in cfg.validate())


def test_shipped_configs_load():
    for name in ("sim.yaml", "sitl.yaml", "drone.yaml"):
        load_config(ROOT / "config" / name).validate()


def make_mission(tmp_path, victims, **detector_overrides):
    cfg = Config()
    cfg.detector.victims = [FakeVictim(n, e) for n, e in victims]
    for k, val in detector_overrides.items():
        setattr(cfg.detector, k, val)
    cfg.report.log_file = str(tmp_path / "victims.jsonl")
    clock = SimClock()
    vehicle = SimVehicle(clock, speed_m_s=cfg.search.speed_m_s)
    detector = FakeDetector(cfg.detector, cfg.camera, vehicle)
    return Mission(cfg, vehicle, FakeCamera(), detector, ConsoleVoice(cfg.voice),
                   Reporter(cfg.report), clock)


def test_finds_all_victims_and_lands(tmp_path):
    truth = [(120, 35), (60, 170)]
    m = make_mission(tmp_path, truth)
    found = m.run()
    assert m.state == State.DONE and m.abort_reason is None
    assert not m.v.state.armed
    assert len(found) == 2
    home = m.v.home
    for n, e in truth:
        lat, lon = geo.offset_to_latlon(*home, n, e)
        assert min(geo.distance_m(lat, lon, v.lat, v.lon) for v in found) < 3.0
    assert len((tmp_path / "victims.jsonl").read_text().splitlines()) == 2


def test_false_positives_are_rejected(tmp_path):
    m = make_mission(tmp_path, [], false_positive_rate=0.02)
    found = m.run()
    assert found == []
    assert m.false_alarms, "expected some false alarms to be investigated and rejected"


def test_low_battery_triggers_rtl(tmp_path):
    m = make_mission(tmp_path, [(120, 35)])
    m.v.drain = 1.0  # %/s, drains fast
    m.run()
    assert m.abort_reason.startswith("battery")
    assert not m.v.state.armed


def test_pilot_takeover_during_takeoff_stops_mission(tmp_path):
    m = make_mission(tmp_path, [])
    orig_step = m.step

    def step():
        if m.state == State.TAKEOFF and m.v.state.alt_m > 5:
            m.v.state.mode = "LOITER"
        orig_step()

    m.step = step
    m.run()
    assert m.state == State.DONE
    assert "LOITER" in m.abort_reason
    assert m.v.state.alt_m < 10, "mission must stop commanding the climb once the pilot takes over"


def test_pilot_takeover_stops_mission(tmp_path):
    m = make_mission(tmp_path, [])
    orig_step = m.step

    def step():
        if m.state == State.SEARCH and m.clock.now() > 60:
            m.v.state.mode = "LOITER"
        orig_step()

    m.step = step
    m.run()
    assert m.state == State.DONE
    assert "LOITER" in m.abort_reason
