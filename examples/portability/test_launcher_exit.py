import csv
import json
import time

import pytest

import run_approach
from rvdlab.run_manifest import verify_run


@pytest.mark.parametrize(("terminal", "outcome", "reason", "error"), [
    ("stop", "STOPPED", "CLIENT_STOP", "STOPPED CLIENT_STOP"),
    ("fault", "FAULT", "RAIL_ENVELOPE", "FAULT RAIL_ENVELOPE"),
    ("disconnect", "FAULT", "EXTERNAL_DISCONNECTED", "controller interrupted"),
])
def test_controller_exit_leaves_a_verifiable_node_record(tmp_path, monkeypatch, terminal, outcome, reason, error):
    def law(sample):
        if sample.step == 0:
            return sample.position_m, (0.0, 0.0, 0.0)
        if terminal == "stop":
            return None
        if terminal == "disconnect":
            raise RuntimeError("controller interrupted")
        return (100.0, 0.0, 0.0), (0.01, 0.0, 0.0)

    monkeypatch.setattr(run_approach.controller, "ApproachController", lambda *_: law)
    with pytest.raises(RuntimeError, match=error):
        run_approach.run("x", tmp_path)

    directory, = (p for p in tmp_path.iterdir() if p.is_dir())
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    assert (summary["outcome"], summary["reason"]) == (outcome, reason)
    assert verify_run(directory).coverage == "sealed"


def test_late_setpoint_keeps_node_watchdog_reason_in_sealed_record(tmp_path, monkeypatch):
    setpoint = run_approach.Node.setpoint

    def delay_second_delivery(node, user, data):
        if data["seq"] == 2:
            remaining = node.stream_deadline - node.clock()
            time.sleep(max(0.0, remaining) + 0.02)
        return setpoint(node, user, data)

    monkeypatch.setattr(run_approach.Node, "setpoint", delay_second_delivery)
    with pytest.raises(RuntimeError, match="FAULT SEND_FAILED"):
        run_approach.run("xy", tmp_path)
    directory, = (p for p in tmp_path.iterdir() if p.is_dir())
    with (directory / "bridge_commands.csv").open(encoding="utf-8", newline="") as stream:
        first, late = csv.DictReader(stream)
    assert first["acknowledged"] == "1"
    assert late["acknowledged"] == "0" and "node reason stream_timeout" in late["detail"]
    assert verify_run(directory).coverage == "sealed"
