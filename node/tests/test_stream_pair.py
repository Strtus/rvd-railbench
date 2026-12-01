"""An independent passing stream must remain visible when pair acceptance fails."""

import json
import runpy

from conftest import ROOT


def test_pair_keeps_both_outcomes_and_requires_concurrency_and_connection_reuse(tmp_path):
    summarize = runpy.run_path(str(ROOT / "tools/soak/run_pair.py"))["summarize"]
    http = {"accepted_tcp_connections": 2, "parsed_requests": 12, "reused_requests": 10,
            "peak_active_handlers": 2, "requests_by_route": {"POST /v1/setpoint": 5}}
    summary = {"status": "passed", "acknowledged_cycles": 5, "missed_schedule_slots": 0,
               "late_acknowledgments": 0, "setpoints_without_confirmed_ack": 0, "http_server": http,
               "stream_elapsed_wall_s": 1.0, "stream_started_monotonic_s": 10.0, "stream_ended_monotonic_s": 11.0}
    for name in ("a", "b"):
        (tmp_path / name).mkdir()
    (tmp_path / "a/summary.json").write_text(json.dumps(summary))
    bad = {**summary, "stream_started_monotonic_s": 11.0, "stream_ended_monotonic_s": 12.0,
           "http_server": {**http, "accepted_tcp_connections": 12, "reused_requests": 0}}
    (tmp_path / "b/summary.json").write_text(json.dumps(bad))
    outcomes = {"a": {"exit_code": 0}, "b": {"exit_code": 0}}
    result = summarize(tmp_path, outcomes, 1.0, 0.2)
    assert result["status"] == "failed" and result["overlap_s"] == 0
    assert result["streams"]["a"]["status"] == result["streams"]["b"]["status"] == "passed"
    assert any("persistent connections" in error for error in result["errors"])
    assert any("overlapped" in error for error in result["errors"])

    (tmp_path / "b/summary.json").unlink()
    result = summarize(tmp_path, {"a": {"exit_code": 0}, "b": {"exit_code": 2}}, 1.0, 0.2)
    assert result["status"] == "failed" and result["streams"]["a"]["acknowledged_cycles"] == 5
    assert any("incomplete stream report" in error for error in result["errors"])
