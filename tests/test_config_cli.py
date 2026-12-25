"""A config preflight must not instantiate any hardware or simulator."""
import json
import sys
from pathlib import Path
import pytest
import run_mission


@pytest.mark.parametrize("filename", ["sim.yaml", "sitl.yaml", "drone.yaml"])
def test_preflight_does_not_build_vehicle(monkeypatch, capsys, filename):
    path = Path(__file__).resolve().parents[1] / "config" / filename
    monkeypatch.setattr(sys, "argv", ["run_mission.py", "-c", str(path), "--check-config"])
    def forbidden(*args, **kwargs):
        pytest.fail("preflight attempted hardware construction")
    monkeypatch.setattr(run_mission, "build", forbidden)
    assert run_mission.main() == 0
    result = json.loads(capsys.readouterr().out)
    assert result["estimated_search_time_s"] > 0
    assert "no hardware connection" in result["note"]
