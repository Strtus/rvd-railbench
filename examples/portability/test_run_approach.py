import json
import math

import pytest

from run_approach import run


@pytest.mark.parametrize("layout", ["x", "xy"])
def test_measured_simulator_approach(tmp_path, layout):
    assert run(layout, tmp_path)
    report, = tmp_path.glob("*.score.json")
    result = json.loads(report.read_text(encoding="utf-8"))
    distance = 0.012 if layout == "x" else math.hypot(0.012, 0.006)
    assert result["start_distance_m"] == pytest.approx(distance)
    assert set(result["final_error_m"]) == set(layout)
    assert math.hypot(*result["final_error_m"].values()) == pytest.approx(result["last_observed_distance_m"])
    assert result["controller_outcome"] == "COMPLETE"
    assert result["tracking_pairs"] == result["matched_observations"] - 1 == 6
