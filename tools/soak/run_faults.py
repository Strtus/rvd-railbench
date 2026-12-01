"""Collect simulator-side evidence for the node's loopback stream fault regression tests."""

import argparse
import json
import os
import sys
import tempfile
from functools import partial
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="new JSON report file")
    args = parser.parse_args()
    if not __debug__:
        parser.error("run without -O so the acceptance assertions execute")
    node_root = Path(__file__).resolve().parents[2] / "node"
    sys.path[:0] = [str(node_root), str(node_root / "tests")]
    os.environ["no_proxy"] = "127.0.0.1"
    try:
        import pytest
    except ModuleNotFoundError:
        parser.exit(2, "Install the node test dependency pytest before running fault acceptance.\n")
    from test_lost_stream_ack import run_lost_ack_trial
    from test_partial_plc_write import run_partial_write_trial

    report = {"scope": "loopback software simulation", "status": "passed", "cases": {}}
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        output = args.output.open("x", encoding="utf-8")
    except OSError as exc:
        parser.exit(2, f"{exc}\n")
    with output, tempfile.TemporaryDirectory() as directory:
        lost_ack = partial(run_lost_ack_trial, Path(directory))
        cases = {
            "modbus_before_second_axis_applies": partial(run_partial_write_trial, after_apply=False),
            "modbus_after_second_axis_applies": partial(run_partial_write_trial, after_apply=True),
            "http_ack_lost": lost_ack,
            "http_ack_and_release_lost": partial(lost_ack, lose_release=True),
            "http_ack_truncated": partial(lost_ack, ack_fault="truncated"),
            "http_ack_wrong_sequence": partial(lost_ack, ack_fault="wrong_sequence"),
        }
        for name, trial in cases.items():
            try:
                report["cases"][name] = {"status": "passed", "evidence": trial()}
            except (Exception, pytest.fail.Exception) as exc:
                report["status"] = "failed"
                report["cases"][name] = {"status": "failed", "error": f"{type(exc).__name__}: {exc}"}
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    print(f"{report['status']}: {args.output}")
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
