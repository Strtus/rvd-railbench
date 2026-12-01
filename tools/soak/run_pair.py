"""Run two independent loopback stream trials concurrently on this host."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys


def run_workers(directory, duration, period):
    script = Path(__file__).with_name("run_stream.py")
    workers, outcomes = {}, {}
    try:
        for name in ("a", "b"):
            command = [sys.executable, "-I", str(script), "--duration-s", str(duration),
                       "--period-s", str(period), "--output", str(directory / name)]
            try:
                with (directory / f"{name}.log").open("x", encoding="utf-8") as log:
                    workers[name] = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            except OSError as exc:
                outcomes[name] = {"error": str(exc)}
        for name, worker in workers.items():
            outcomes[name] = {"exit_code": worker.wait()}
    finally:
        for worker in workers.values():
            if worker.poll() is None:
                worker.terminate()
            worker.wait()
    return outcomes


def summarize(directory, outcomes, duration, period):
    expected = math.ceil(duration / period)
    errors, intervals = [], []
    for name, outcome in outcomes.items():
        try:
            data = json.loads((directory / name / "summary.json").read_text(encoding="utf-8"))
            outcome.update({k: data.get(k) for k in ("status", "acknowledged_cycles", "missed_schedule_slots",
                                                      "late_acknowledgments", "setpoints_without_confirmed_ack",
                                                      "http_server", "stream_elapsed_wall_s")})
            if "error" in data:
                outcome["error"] = data["error"]
            http = data["http_server"]
            intervals.append((data["stream_started_monotonic_s"], data["stream_ended_monotonic_s"]))
            if (outcome.get("exit_code") != 0 or data["status"] != "passed"
                    or data["acknowledged_cycles"] != expected or data["missed_schedule_slots"]
                    or data["late_acknowledgments"] or data["setpoints_without_confirmed_ack"]):
                errors.append(f"{name}: stream acceptance failed")
            if (http["requests_by_route"].get("POST /v1/setpoint", 0) != expected
                    or http["accepted_tcp_connections"] <= 0 or http["reused_requests"] <= 0):
                errors.append(f"{name}: expected setpoints and persistent connections were not observed")
        except (OSError, ValueError, TypeError, KeyError) as exc:
            errors.append(f"{name}: incomplete stream report: {exc}")
    overlap = 0.0
    if len(intervals) == 2:
        overlap = max(0.0, min(end for _, end in intervals) - max(start for start, _ in intervals))
    if overlap < 0.9 * duration:
        errors.append("less than 90% of the requested stream time overlapped on this host")
    return {"status": "failed" if errors else "passed", "duration_requested_s": duration, "period_s": period,
            "overlap_s": overlap, "streams": outcomes, "errors": errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="new directory for both streams and the summary")
    parser.add_argument("--duration-s", type=float, default=600.0)
    parser.add_argument("--period-s", type=float, default=0.2)
    args = parser.parse_args()
    if not math.isfinite(args.duration_s) or args.duration_s <= 0 or not 0.01 <= args.period_s <= 1.5:
        parser.error("duration must be finite and positive; period must be in [0.01, 1.5] seconds")
    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except OSError as exc:
        parser.exit(2, f"{exc}\n")
    outcomes = run_workers(args.output, args.duration_s, args.period_s)
    report = summarize(args.output, outcomes, args.duration_s, args.period_s)
    (args.output / "pair-summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n",
                                                  encoding="utf-8")
    print(f"{report['status']}: {report['overlap_s']:.3f}s overlap; {args.output}")
    for error in report["errors"]:
        print(error, file=sys.stderr)
    return 0 if report["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
