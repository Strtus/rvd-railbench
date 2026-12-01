"""Test a partial multiaxis setpoint on the loopback PLC, including a lost write response."""

from __future__ import annotations

import copy
from typing import Any

import pytest
from conftest import wait_for
from plc_emulator import PlcEmulator
from test_plc import PROFILE

from rvd_railnode.node import Node, Rejected, Settings
from rvd_railnode.plc import PlcBackend
from rvd_railnode.profile import validate


def _capture_partial_write(*, after_apply: bool) -> dict[str, Any]:
    """Return JSON-ready node observations and independent PLC evidence for one isolated trial."""
    profile = copy.deepcopy(PROFILE)
    profile["axes"]["y"] = {**profile["axes"]["x"], "target_d": 30, "speed_d": 31, "encoder_d": 32,
                            "start_m": 4, "stop_m": 41}
    profile = validate(profile)
    start = {"x": 1000, "z": 60000, "y": 1000}
    intended = {"x": 1150, "z": 60400, "y": 1170}
    targets = {a: (v - profile["axes"][a]["zero"]) * profile["axes"][a]["scale"] for a, v in intended.items()}
    lease_request = {"mode": "stream", "axes": list(intended), "period_s": 0.2, "timeout_s": 2.5}

    with PlcEmulator(profile, start) as plc:
        profile["modbus"].update(host="127.0.0.1", port=plc.port, timeout_s=0.5)
        node = Node(PlcBackend(profile, allow_motion=True), Settings(poll_s=0.05))

        def send(lease: dict, sequence: int, goal: dict) -> dict:
            return node.setpoint("operator", {"lease_id": lease["lease_id"], "seq": sequence,
                                               "deadline": node.clock() + 2, "position": goal, "speed": 0.04})

        node.start()
        try:
            wait_for(lambda: node.snapshot()["sensors"]["encoders"]["ok"])
            lease = node.acquire("operator", lease_request)
            send(lease, 1, {"x": 0.025})
            wait_for(lambda: plc.get_d(12) < start["x"])
            plc.drop_target_write("z", intended, after_apply=after_apply)
            with pytest.raises(Rejected, match="command failed") as failed:
                send(lease, 2, targets)

            wait_for(lambda: not node.snapshot()["armed"])
            state = node.snapshot(fresh=True)
            with plc.lock:
                stopped = {name: {
                    "moving": axis.moving,
                    "encoder": plc.get_d(axis.spec["encoder_d"]),
                    "target": plc.get_d(axis.spec["target_d"]),
                    "speed": plc.get_d(axis.spec["speed_d"]),
                } for name, axis in plc.axes.items()}
                stopped_servo = {"enabled": plc.get_d(23), "closed": plc.get_d(24)}
            with pytest.raises(Rejected, match="faulted"):
                node.acquire("operator", lease_request)

            node.reset("operator", local=True)
            with pytest.raises(Rejected, match="valid control lease") as stale:
                send(lease, 3, targets)
            new_lease = node.acquire("operator", lease_request)
            ack = send(new_lease, 1, {"y": 0.12})
            wait_for(lambda: plc.get_d(32) > start["y"])
            node.release("operator", {"lease_id": new_lease["lease_id"]})
            with plc.lock:
                return {
                    "phase": "applied_before_response_loss" if after_apply else "disconnected_before_apply",
                    "command_order": list(targets),
                    "intended_counts": intended, "initial_counts": start,
                    "node": {"error_status": failed.value.status, "fault": state["fault"],
                             "reason": state["reason"], "lease_revoked": state["control"] is None},
                    "plc": {"targets_at_disconnect": plc.targets_at_drop, "moving_at_disconnect": plc.moving_at_drop,
                            "original_target_requests": dict(plc.target_requests),
                            "original_target_applications": dict(plc.target_applications),
                            "after_stop": stopped, "servo_after_stop": stopped_servo},
                    "recovery": {"stale_lease_status": stale.value.status,
                                 "new_lease": new_lease["lease_id"] != lease["lease_id"],
                                 "accepted_seq": ack["accepted_seq"], "y_encoder": plc.get_d(32)},
                }
        finally:
            node.close()


def run_partial_write_trial(*, after_apply: bool) -> dict[str, Any]:
    result = _capture_partial_write(after_apply=after_apply)
    node, plc, recovery = result["node"], result["plc"], result["recovery"]
    assert node["error_status"] == 503 and node["fault"].startswith("COMMAND_FAILED:")
    assert node["lease_revoked"] and node["reason"] == "command_failed"
    assert plc["moving_at_disconnect"]["x"]
    prior, requested = result["initial_counts"], result["intended_counts"]
    assert plc["targets_at_disconnect"] == {"x": requested["x"], "z": requested["z"] if after_apply else prior["z"],
                                            "y": prior["y"]}
    assert plc["original_target_requests"] == {"x": 1, "z": 1, "y": 0}
    assert plc["original_target_applications"] == {"x": 1, "z": int(after_apply), "y": 0}
    assert all(not a["moving"] and a["speed"] == 0 and a["target"] == a["encoder"]
               for a in plc["after_stop"].values())
    assert plc["servo_after_stop"] == {"enabled": 0, "closed": 1}
    assert recovery["stale_lease_status"] == 409 and recovery["new_lease"]
    assert recovery["accepted_seq"] == 1 and recovery["y_encoder"] > prior["y"]
    return result


@pytest.mark.parametrize("after_apply", [False, True], ids=["before-write", "after-write-before-ack"])
def test_partial_target_write_stops_all_axes_and_never_replays(after_apply):
    run_partial_write_trial(after_apply=after_apply)
