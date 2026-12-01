from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from rvd_railnode.backend import BackendError, create
from rvd_railnode.drivers import get_driver
from rvd_railnode.profile import ProfileError, validate


EXAMPLE = Path(__file__).resolve().parents[2] / "examples/portability/xy-corexy-node.json"


def profile():
    data = json.loads(EXAMPLE.read_text(encoding="utf-8"))
    for spec in data["axes"].values():
        spec.update(start=0.0, minimum=-1.0, maximum=1.0, max_speed=1.0, acceleration=20.0)
    for spec in data["motors"].values():
        spec.update(minimum=-1.0, maximum=1.0, max_speed=0.1, acceleration=20.0)
    return data


@pytest.fixture
def rig():
    now = [0.0]
    data = profile()
    data["axes"]["x"]["hold"] = True
    backend = create(validate(data), True, clock=lambda: now[0])
    return backend, now


@pytest.mark.parametrize("axis,expected", [("x", {"a": 0.125, "b": 0.125}), ("y", {"a": 0.125, "b": -0.125})])
def test_one_cartesian_axis_moves_two_motors(rig, axis, expected):
    backend, now = rig
    backend.arm([axis])
    backend.command({axis: 0.125}, {axis: 0.2})
    now[0] = 10.0
    feedback = backend.read()
    assert feedback.positions == pytest.approx({"x": 0.0, "y": 0.0, axis: 0.125})
    assert backend.status["motor_positions_m"] == pytest.approx(expected)
    assert backend.status["feedback_source"] == "simulated"
    assert get_driver(backend.name).evidence == "simulated"


@pytest.mark.parametrize("sign,driven,still", [(1, "a", "b"), (-1, "b", "a")])
def test_diagonal_respects_motor_speed_and_inverse_feedback(rig, sign, driven, still):
    backend, now = rig
    backend.arm(["x", "y"])
    backend.command({"x": 0.1, "y": sign * 0.1}, {"x": 1.0, "y": 1.0})
    # The driven motor travels 0.2 m. A smooth cubic needs 3 seconds at its 0.1 m/s peak.
    last = 0.0
    rates = []
    for tick in range(1, 301):
        now[0] = tick / 100
        cartesian = backend.read().positions
        belts = backend.status["motor_positions_m"]
        assert belts[still] == pytest.approx(0)
        assert cartesian["x"] == pytest.approx((belts["a"] + belts["b"]) / 2)
        assert cartesian["y"] == pytest.approx((belts["a"] - belts["b"]) / 2)
        rates.append((belts[driven] - last) * 100)
        last = belts[driven]
    assert max(rates) == pytest.approx(0.1, abs=0.00001)
    assert last == pytest.approx(0.2)


def test_motor_acceleration_sets_arrival_time():
    now = [0.0]
    data = profile()
    data["motors"]["a"].update(max_speed=10.0, acceleration=0.3)
    backend = create(validate(data), True, clock=lambda: now[0])
    backend.arm(["x", "y"])
    backend.command({"x": 0.1, "y": 0.1}, {"x": 1.0, "y": 1.0})
    # 6 * 0.2 / duration**2 <= 0.3 gives a two-second rest-to-rest move.
    now[0] = 1.0
    assert backend.read().positions == pytest.approx({"x": 0.05, "y": 0.05})
    now[0] = 2.0
    assert backend.read().positions == pytest.approx({"x": 0.1, "y": 0.1})


def test_feedback_is_continuous_and_retarget_restarts_from_rest():
    data = profile()
    data["axes"]["x"]["resolution"] = 0.01
    now = [0.0]
    backend = create(validate(data), True, clock=lambda: now[0])
    backend.arm(["x"])
    backend.command({"x": 0.1}, {"x": 0.1})
    now[0] = 0.74
    before = backend.read().positions["x"]
    now[0] = 0.75
    at_update = backend.read().positions["x"]
    incoming_speed = (at_update - before) / 0.01
    backend.command({"x": 0.015}, {"x": 0.1})
    assert backend.read().positions["x"] == at_update
    now[0] += 0.00001
    after_update = backend.read().positions["x"]
    assert 0 < (at_update - after_update) / 0.00001 < incoming_speed / 100
    now[0] = 10.0
    assert backend.read().positions["x"] == pytest.approx(0.015)


@pytest.mark.parametrize("y,motor", [(0.45, "A"), (-0.45, "B")])
def test_cartesian_in_bounds_target_can_exceed_belt_travel(rig, y, motor):
    backend, now = rig
    backend.arm(["x", "y"])
    backend.command({"x": 0.125}, {"x": 0.1})
    now[0] = 0.25
    with pytest.raises(BackendError, match=f"motor {motor} target"):
        backend.command({"x": 0.75, "y": y}, {"x": 0.5, "y": 0.5})
    now[0] = 10.0
    # A rejected plan never replaces the previous one. The node's stop policy runs above the driver.
    assert backend.read().positions == pytest.approx({"x": 0.125, "y": 0.0})


def test_stop_freezes_both_motor_coordinates_and_holds_only_selected_axis(rig):
    backend, now = rig
    backend.arm(["x", "y"])
    backend.command({"x": 0.2, "y": 0.1}, {"x": 0.2, "y": 0.2})
    now[0] = 0.5
    at_stop = backend.read().positions
    belts = dict(backend.status["motor_positions_m"])
    assert 0 < at_stop["y"] < at_stop["x"] < 0.2
    backend.stop(force=True, keep={"x", "y"})
    assert backend.armed == {"x"}
    with pytest.raises(BackendError):
        backend.command({"y": 0.1}, {"y": 0.2})
    now[0] = 10.0
    assert backend.read().positions == at_stop
    assert backend.status["motor_positions_m"] == belts
    backend.stop(force=True)
    assert not backend.active


def test_example_accepts_an_x_only_update_at_its_nonzero_start():
    backend = create(validate(json.loads(EXAMPLE.read_text(encoding="utf-8"))), True, clock=lambda: 0.0)
    backend.arm(["x"])
    backend.command({"x": 17.999}, {"x": 0.01})
    assert backend.read().positions == pytest.approx({"x": 18, "y": 0.03})


@pytest.mark.parametrize("sign", [-1, 1])
def test_decimal_motor_boundary_is_clamped_but_two_ulp_excursion_is_refused(sign):
    data = profile()
    data["motors"]["a"].update(minimum=-0.3, maximum=0.3)
    now = [0.0]
    boundary = sign * 0.3
    goal = {"x": sign * 0.1, "y": sign * 0.2}
    for axis, value in goal.items():
        data["axes"][axis].update(start=value, hold=True, park=value)
    backend = create(validate(data), True, clock=lambda: now[0])
    assert backend.read().positions == pytest.approx(goal)
    assert backend.status["motor_positions_m"]["a"] == boundary
    backend.arm(["x", "y"])
    speeds = {"x": 0.1, "y": 0.1}
    backend.command({"x": 0, "y": 0}, speeds)
    now[0] = 10.0
    backend.command(goal, speeds)
    now[0] = 20.0
    assert backend.read().positions == pytest.approx(goal)
    assert backend.status["motor_positions_m"]["a"] == boundary
    outside = math.nextafter(math.nextafter(boundary, sign * math.inf), sign * math.inf)
    with pytest.raises(BackendError, match="motor A target"):
        backend.command({"x": outside, "y": 0.0}, speeds)


def test_profile_rejects_unreachable_start_park_and_invalid_motor_settings():
    data = profile()
    data["axes"]["x"]["start"], data["axes"]["y"]["start"] = 0.8, 0.6
    with pytest.raises(ProfileError, match="motor A target"):
        validate(data)
    data = profile()
    for axis in data["axes"].values():
        axis.update(park=0.8, hold=True)
    with pytest.raises(ProfileError, match="motor A target"):
        validate(data)
    data = profile()
    data["motors"]["a"]["max_speed"] = 0
    with pytest.raises(ProfileError, match="motors.a.max_speed"):
        validate(data)
    data = profile()
    del data["motors"]["b"]
    with pytest.raises(ProfileError, match="both motors"):
        validate(data)
