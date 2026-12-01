"""Acceptance checks for the standalone, real-clock loopback test rig."""

import csv
import json
import subprocess
import sys
from types import SimpleNamespace

import pytest

from conftest import ROOT


SCRIPT = ROOT / "tools/soak/run_stream.py"


def test_soak_rechecks_monotonic_time_after_an_early_wake(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    import run_stream

    readings = iter([100.0, 101.594, 101.61])
    waits = []
    clock = SimpleNamespace(monotonic=lambda: next(readings), sleep=waits.append)
    monkeypatch.setattr(run_stream, "time", clock)
    run_stream.wait_until_elapsed(100.0, 1.6)
    assert waits == pytest.approx([1.6, 0.006])


def test_soak_runs_in_isolated_python_and_refuses_to_overwrite(tmp_path):
    destination = tmp_path / "stream"
    command = [sys.executable, "-I", "-S", str(SCRIPT), "--duration-s", "1.6", "--period-s", "0.4",
               "--output", str(destination)]
    process = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, timeout=40)
    assert process.returncode == 0, (process.stdout, process.stderr)
    summary = (destination / "summary.json").read_bytes()
    result = json.loads(summary)
    assert result["status"] == "passed" and result["stream_elapsed_wall_s"] >= 1.6
    assert result["stream_ended_monotonic_s"] - result["stream_started_monotonic_s"] == result["stream_elapsed_wall_s"]
    assert result["attempted_cycles"] == result["acknowledged_cycles"] == 4
    assert result["setpoints_attempted"] == 4 and result["setpoints_without_confirmed_ack"] == 0
    assert result["missed_schedule_slots"] == result["late_acknowledgments"] == result["unattempted_cycles"] == 0
    assert result["heartbeat_acknowledgments"] > 0 and result["modbus_tcp_requests"] > 4
    assert result["lease_released"] and result["servo_disabled_and_brake_closed"]
    with (destination / "cycles.csv").open(newline="") as samples:
        rows = list(csv.DictReader(samples))
    assert [int(row["ack_seq"]) for row in rows] == [1, 2, 3, 4]
    assert all(int(row["sample_seq_delta"]) > 0 for row in rows[1:])
    assert len({row["x_m"] for row in rows}) > 1 and len({row["z_m"] for row in rows}) > 1
    assert result["timing_seconds"]["command_ack_s"]["count"] == 4
    http = result["http_server"]
    assert http["requests_by_route"]["POST /v1/setpoint"] == 4
    assert http["requests_by_route"]["POST /v1/heartbeat"] == result["heartbeat_acknowledgments"]
    assert sum(http["requests_by_route"].values()) == http["parsed_requests"]
    assert http["parsed_requests"] - http["reused_requests"] == http["accepted_tcp_connections"]
    assert 1 <= http["peak_active_handlers"] <= http["accepted_tcp_connections"]
    second = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, timeout=10)
    assert second.returncode == 2 and (destination / "summary.json").read_bytes() == summary


def test_soak_has_no_external_address_or_profile_option(tmp_path):
    for flag in ("--profile", "--node", "--host", "--port"):
        process = subprocess.run([sys.executable, "-I", "-S", str(SCRIPT), "--output", str(tmp_path / "out"),
                                  flag, "unreachable"], cwd=tmp_path, capture_output=True, text=True, timeout=10)
        assert process.returncode == 2 and "unrecognized arguments" in process.stderr
    assert not (tmp_path / "out").exists()


def test_soak_read_failure_records_no_setpoint_attempt(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    import run_stream

    real_state = run_stream.SoakClient.state

    def fail_stream_read(self, fresh=False):
        if self.lease and fresh:
            raise RuntimeError("injected state read failure")
        return real_state(self, fresh)

    monkeypatch.setattr(run_stream.SoakClient, "state", fail_stream_read)
    destination = tmp_path / "failed"
    report = run_stream.run(destination, 1.0, 0.2)
    assert report["status"] == "failed" and report["attempted_cycles"] == 1
    assert report["setpoints_attempted"] == report["setpoints_without_confirmed_ack"] == 0
    assert report["http_server"]["accepted_tcp_connections"] > 0
    assert report["http_server"]["requests_by_route"].get("POST /v1/setpoint", 0) == 0
    assert json.loads((destination / "summary.json").read_text())["http_server"] == report["http_server"]
    with (destination / "cycles.csv").open(newline="") as samples:
        [row] = csv.DictReader(samples)
    assert row["error_stage"] == "fresh_state" and "injected state read failure" in row["error"]
