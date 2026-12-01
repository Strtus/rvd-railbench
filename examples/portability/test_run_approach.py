import hashlib
import json
import math

import pytest

import controller
from run_approach import EXAMPLES, run


@pytest.mark.parametrize(("layout", "architecture"), [
    ("x", "independent"), ("xy", "independent"), ("xy", "coordinated"), ("xy", "corexy"),
])
def test_measured_simulator_approach(tmp_path, layout, architecture):
    assert run(layout, tmp_path, architecture)
    report, = tmp_path.glob("*.score.json")
    result = json.loads(report.read_text(encoding="utf-8"))
    distance = 0.012 if layout == "x" else math.hypot(0.012, 0.006)
    assert result["start_distance_m"] == pytest.approx(distance)
    assert set(result["final_error_m"]) == set(layout)
    assert math.hypot(*result["final_error_m"].values()) == pytest.approx(result["last_observed_distance_m"])
    assert result["controller_outcome"] == "COMPLETE"
    assert result["tracking_pairs"] == result["matched_observations"] - 1 == 6
    assert result["architecture"] == architecture
    directory, = (p for p in tmp_path.iterdir() if p.is_dir())
    identity = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))["external_controller"]
    assert identity["version"] == controller.VERSION
    for key, name in (("artifact", "controller.py"), ("parameters", "parameters.json")):
        data = (EXAMPLES / name).read_bytes()
        assert identity[key] == {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}
