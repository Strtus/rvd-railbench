"""Group ownership, interpolation and interruption on a deterministic simulated clock."""

import pytest

from conftest import ROOT
from rvd_railnode.backend import BackendError, create
from rvd_railnode.coordinated import CoordinatedBackend
from rvd_railnode.node import Node
from rvd_railnode.profile import load


def make_backend(axes=("x", "y"), allow_motion=True):
    now = [0.0]
    profile = {"driver": "coordinated-simulator", "axes": {
        name: {"minimum": -1, "maximum": 1, "max_speed": 1, "acceleration": 4, "tolerance": 0.0001}
        for name in axes
    }}
    return CoordinatedBackend(profile, allow_motion, clock=lambda: now[0]), now


def test_packaged_xy_profile_reports_a_simulated_group_driver():
    profile = load(ROOT / "examples/portability/xy-coordinated-node.json")
    backend = create(profile, allow_motion=False)
    node = Node(backend)
    capabilities = node.capabilities()
    assert capabilities["driver_id"] == "coordinated-simulator"
    assert capabilities["driver_evidence"] == "simulated"
    assert capabilities["command_model"] == "coordinated-position"
    assert set(capabilities["axes"]) == {"x", "y"}
    assert not capabilities["motion_enabled"]
    assert backend.read().positions == {"x": 18.0, "y": 0.03}
    backend.close()


def test_group_arrives_together_with_individual_speed_caps_and_repeat_command():
    driver, now = make_backend()
    driver.arm(["x", "y"])
    targets, speeds = {"x": 0.8, "y": -0.2}, {"x": 0.4, "y": 0.2}
    driver.command(targets, speeds)
    # X needs 3 s to keep its peak speed at 0.4 m/s. Both axes follow the same progress.
    for t in (0.5, 1.0, 1.5, 2.5):
        now[0] = t
        sample = driver.read()
        u = t / 3
        progress = u * u * (3 - 2 * u)
        assert sample.positions == pytest.approx({"x": 0.8 * progress, "y": -0.2 * progress})
        assert sample.time == t and sample.raw == {}
        driver.command(targets, speeds)
    now[0] = 3.01
    assert driver.read().positions == targets
    assert driver.status["feedback_source"] == "simulated" and driver.connected
    assert driver.status["feedback_quantization"] == "continuous-ideal"
    assert driver.status["resolution_role"] == "advertised-axis-increment-not-applied-to-feedback"
    assert driver.status["acceleration_limit_scope"] == "rest-to-rest-segment"
    assert driver.status["retarget_model"] == "instantaneous-velocity-reset"
    assert driver.status["stop_model"] == "instantaneous-position-hold"


def test_acceleration_can_set_group_duration():
    driver, now = make_backend()
    driver.arm(["x", "y"])
    driver.command({"x": 1 / 6, "y": 1 / 12}, {"x": 1, "y": 1})
    # X needs sqrt(6 * distance / acceleration) = 0.5 s.
    now[0] = 0.25
    assert driver.read().positions == pytest.approx({"x": 1 / 12, "y": 1 / 24})
    now[0] = 0.5
    assert driver.read().positions == {"x": 1 / 6, "y": 1 / 12}


@pytest.mark.parametrize(("targets", "speeds"), [
    ({"x": -0.5, "y": 1.1}, {"x": 0.1, "y": 0.1}),
    ({"x": -0.5, "y": 0.3}, {"x": 0.1, "y": 1.1}),
    ({"x": -0.5, "y": 0.3}, {"x": 0.1}),
    ({"x": -0.5, "y": float("nan")}, {"x": 0.1, "y": 0.1}),
    ({"x": -0.5, "z": 0.3}, {"x": 0.1, "z": 0.1}),
    ({"x": -0.5, "y": 0.3}, {"x": 0.1, "y": True}),
], ids=["travel", "speed", "missing-speed", "nonfinite", "unarmed", "boolean"])
def test_invalid_member_leaves_the_previous_group_trajectory_intact(targets, speeds):
    driver, now = make_backend()
    driver.arm(["x", "y"])
    driver.command({"x": 0.8, "y": -0.2}, {"x": 0.4, "y": 0.2})
    now[0] = 1
    with pytest.raises(BackendError):
        driver.command(targets, speeds)
    now[0] = 1.5
    assert driver.read().positions == pytest.approx({"x": 0.4, "y": -0.1})


def test_partial_retarget_preserves_other_goal_and_group_stop_freezes_both():
    driver, now = make_backend()
    driver.arm(["x", "y"])
    driver.command({"x": 0.8, "y": -0.2}, {"x": 0.4, "y": 0.2})
    now[0] = 1.5
    here = driver.read().positions
    driver.command({"x": 0.0}, {"x": 0.2})
    assert driver.read().positions == here
    now[0] = 3.0  # halfway through the replacement segment
    assert driver.read().positions == pytest.approx({"x": 0.2, "y": -0.15})
    now[0] = 4.51
    assert driver.read().positions == {"x": 0.0, "y": -0.2}
    driver.command({"x": 0.2, "y": 0.1}, {"x": 0.2, "y": 0.2})
    now[0] += 0.3
    stopped = driver.read().positions
    driver.stop(force=True)
    assert not driver.active
    now[0] += 8
    assert driver.read().positions == stopped
    with pytest.raises(BackendError, match="not armed"):
        driver.command({"y": 0.1}, {"y": 0.2})
    driver.arm(["x"])
    driver.command({"x": 1.0}, {"x": 0.5})
    now[0] += 4
    assert driver.read().positions == {"x": 1.0, "y": stopped["y"]}


def test_single_axis_and_read_only_operations():
    driver, now = make_backend(axes=("x",))
    with pytest.raises(BackendError, match="available motion axes"):
        driver.arm(["x", "y"])
    assert not driver.armed
    driver.arm(["x"])
    driver.command({"x": 0.2}, {"x": 0.1})
    now[0] = 4
    assert driver.read().positions == {"x": 0.2}
    driver.close()
    assert not driver.active
    read_only, _ = make_backend(allow_motion=False)
    assert read_only.read().positions == {"x": 0.0, "y": 0.0}
    with pytest.raises(BackendError, match="read-only"):
        read_only.arm(["x"])
    with pytest.raises(BackendError, match="read-only"):
        read_only.command({"x": 1}, {"x": 1})
