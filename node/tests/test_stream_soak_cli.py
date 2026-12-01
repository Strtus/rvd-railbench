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
    assert result["attempted_cycles"] == result["acknowledged_cycles"] == 4
    assert result["missed_schedule_slots"] == result["late_acknowledgments"] == result["unattempted_cycles"] == 0
    assert result["heartbeat_acknowledgments"] > 0 and result["modbus_tcp_requests"] > 4
    assert result["lease_released"] and result["servo_disabled_and_brake_closed"]
    with (destination / "cycles.csv").open(newline="") as samples:
        rows = list(csv.DictReader(samples))
    assert [int(row["ack_seq"]) for row in rows] == [1, 2, 3, 4]
    assert all(int(row["sample_seq_delta"]) > 0 for row in rows[1:])
    assert len({row["x_m"] for row in rows}) > 1 and len({row["z_m"] for row in rows}) > 1
    assert result["timing_seconds"]["command_ack_s"]["count"] == 4
    second = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, timeout=10)
    assert second.returncode == 2 and (destination / "summary.json").read_bytes() == summary


def test_soak_has_no_external_address_or_profile_option(tmp_path):
    for flag in ("--profile", "--node", "--host", "--port"):
        process = subprocess.run([sys.executable, "-I", "-S", str(SCRIPT), "--output", str(tmp_path / "out"),
                                  flag, "unreachable"], cwd=tmp_path, capture_output=True, text=True, timeout=10)
        assert process.returncode == 2 and "unrecognized arguments" in process.stderr
    assert not (tmp_path / "out").exists()
