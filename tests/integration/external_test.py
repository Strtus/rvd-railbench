"""Exercise the external runtime against a loopback controller and simulated rail."""

import csv
import hashlib
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time


def run_case(rail, root, directory, replies, max_steps=2, disconnect=False, *, extra_config=None,
             log=None, export_failed=False, identification=()):
    with socket.create_server(("127.0.0.1", 0)) as listener:
        listener.settimeout(8)
        command = [
            str(rail), "--config", str(root / "examples/simulink/rail-demo.ini"),
            "--external-port", str(listener.getsockname()[1]), "--external-name", "test-controller",
            "--max-steps", str(max_steps), "--experiment-dir", str(directory),
        ]
        command.extend(identification)
        if extra_config is not None:
            command.extend(["--config", str(extra_config)])
        if log is not None:
            command.extend(["--log", str(log)])
        process = subprocess.Popen(command, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        states = []
        result = None
        started = time.monotonic()
        try:
            peer, _ = listener.accept()
            with peer, peer.makefile("rw", encoding="ascii", newline="\n") as stream:
                peer.settimeout(5)
                for index, reply in enumerate(replies):
                    sample = stream.readline().split()
                    assert len(sample) == 7 and sample[0] == "STATE", sample
                    assert int(sample[1]) == index
                    assert math.isfinite(float(sample[2]))
                    assert int(sample[3]) >= 0
                    states.append([float(value) for value in sample[4:]])
                    if reply is not None:
                        stream.write(reply + "\n")
                        stream.flush()
                if not disconnect:
                    result = stream.readline().strip()
            output, errors = process.communicate(timeout=8)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate(timeout=8)
        elapsed = time.monotonic() - started

    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    metadata = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    assert metadata["controller"] == "external-reference" and metadata["hardware"] is False, metadata
    assert metadata["external_name"] == "test-controller" and "weights_sha256" not in metadata, metadata
    assert summary["exit_code"] == process.returncode, (summary, output, errors)
    assert ("cannot export compatibility CSV" in errors) == export_failed, errors
    assert summary["interventions"] is None, summary
    if result is not None and (result or summary["reason"] != "EXTERNAL_TIMEOUT"):
        assert result == f"END {summary['outcome']} {summary['reason']}", (result, summary, errors)
    for line in (directory / "checksums.sha256").read_text(encoding="utf-8").splitlines():
        digest, filename = line.split("  ", 1)
        assert hashlib.sha256((directory / filename).read_bytes()).hexdigest() == digest, filename
    return states, summary, elapsed


def assert_outcome(summary, outcome, reason):
    assert (summary["outcome"], summary["reason"]) == (outcome, reason), summary
    assert (summary["exit_code"] == 0) == (outcome != "FAULT"), summary


def main(rail, replay, root):
    with tempfile.TemporaryDirectory(prefix="external-runtime-") as temporary:
        scratch = Path(temporary)
        success = scratch / "complete"
        states, summary, _ = run_case(
            rail, root, success, ["REF 0 0.45 -0.15 0 -0.10 0 0", "REF 1 0.40 -0.15 0 -0.10 0 0"]
        )
        assert_outcome(summary, "COMPLETE", "MAX_STEPS")
        assert "external_controller" not in json.loads((success / "metadata.json").read_text(encoding="utf-8"))
        assert summary["controller_steps"] == 2, summary
        assert abs(states[0][0] - 0.5) < 1e-6 and abs(states[1][0] - 0.45) < 0.004, states
        with (success / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        assert rows[0]["status"] == "RUN" and abs(float(rows[0]["tx"]) - 0.005) < 1e-8, rows
        assert rows[-1]["status"] == "COMPLETE" and abs(float(rows[-1]["rail_x"]) - 0.01) < 0.001, rows
        replay_result = subprocess.run([str(replay), str(success)], cwd=root, capture_output=True, text=True, timeout=8)
        assert replay_result.returncode != 0 and "external" in replay_result.stderr.lower(), replay_result
        snapshot = subprocess.run([str(rail), "--config", str(success / "configuration.ini")],
                                  cwd=root, capture_output=True, text=True, timeout=8)
        assert snapshot.returncode == 2 and "--external-port" in snapshot.stderr, snapshot

        half_second = scratch / "half-second.ini"
        half_second.write_text("[controller]\nperiod_s = 0.5\n", encoding="utf-8")
        half_run = scratch / "half-second"
        _, summary, _ = run_case(
            rail, root, half_run, ["REF 0 0.48 -0.15 0 -0.04 0 0", "REF 1 0.46 -0.15 0 -0.04 0 0"],
            extra_config=half_second,
        )
        assert_outcome(summary, "COMPLETE", "MAX_STEPS")
        with (half_run / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
            half_rows = list(csv.DictReader(stream))
        assert len(half_rows) == 3 and half_rows[-1]["status"] == "COMPLETE", half_rows
        for before, after in zip(half_rows, half_rows[1:]):
            assert math.isclose(float(after["t_tick"]) - float(before["t_tick"]), 0.5, abs_tol=1e-8)
        assert abs(float(half_rows[-1]["rail_x"]) - 0.004) < 0.001, half_rows
        half_config = (half_run / "configuration.ini").read_text(encoding="utf-8")
        assert "type = external-reference\nperiod_s = 0.5\n" in half_config, half_config

        if (success / "TRAJECTORY.csv").exists():
            alias = scratch / "ExternalAlias"
            export_alias = scratch / "externalalias" / "TRAJECTORY.csv"
            _, summary, _ = run_case(rail, root, alias, ["STOP 0"], log=export_alias)
            assert_outcome(summary, "STOPPED", "CLIENT_STOP")
            assert (alias / "trajectory.csv").stat().st_size > 0
        _, summary, _ = run_case(rail, root, scratch / "failed-export", ["STOP 0"],
                                 log=scratch / "missing" / "copy.csv", export_failed=True)
        assert_outcome(summary, "STOPPED", "CLIENT_STOP")

        controller_digest = "ab" * 32
        parameters_digest = "07" * 32
        identification = ["--external-version", '试验/"α" 1.0', "--external-controller-fingerprint",
                          controller_digest + ":18446744073709551615", "--external-parameters-fingerprint",
                          parameters_digest + ":0"]
        _, summary, _ = run_case(rail, root, scratch / "stop", ["STOP 0"], identification=identification)
        identity = json.loads((scratch / "stop/metadata.json").read_text(encoding="utf-8"))["external_controller"]
        assert identity == {"version": '试验/"α" 1.0', "artifact": {"sha256": controller_digest, "bytes": 2**64 - 1},
                            "parameters": {"sha256": parameters_digest, "bytes": 0}}, identity
        assert_outcome(summary, "STOPPED", "CLIENT_STOP")
        assert summary["controller_steps"] == 0
        invalid = [identification]  # Provenance without --external-port.
        for version in ("", "a\nb", "试" * 27):
            invalid.append(["--external-port", "1", "--external-version", version])
        for value in ("xyz:12", "A" * 64 + ":1", controller_digest + ":-1", controller_digest + ":1x",
                      controller_digest + ":18446744073709551616"):
            invalid.append(["--external-port", "1", "--external-controller-fingerprint", value])
        for args in invalid:
            bad = scratch / "invalid-identity"
            result = subprocess.run([str(rail), *args, "--experiment-dir", str(bad)], cwd=root,
                                    capture_output=True, text=True, timeout=8)
            assert result.returncode == 2 and not bad.exists(), (args, result)
        _, summary, _ = run_case(rail, root, scratch / "protocol", ["REF 1 0.45 -0.15 0 -0.10 0 0"])
        assert_outcome(summary, "FAULT", "EXTERNAL_PROTOCOL")
        _, summary, _ = run_case(rail, root, scratch / "nonfinite", ["REF 0 0.45 -0.15 0 nan 0 0"])
        assert_outcome(summary, "FAULT", "EXTERNAL_PROTOCOL")
        _, summary, _ = run_case(rail, root, scratch / "speed", ["REF 0 0.45 -0.15 0 -1 0 0"])
        assert_outcome(summary, "FAULT", "RAIL_SPEED")
        rejected = json.loads((scratch / "speed" / "commands.jsonl").read_text())
        assert rejected["controller"] == "external-reference" and rejected["reason"] == "RAIL_SPEED", rejected
        assert rejected["target_m"] is not None and rejected["dispatch_called"] is False, rejected
        assert rejected["response"] is None and rejected["bridge_progress"] == "not_attempted", rejected
        delivered = [json.loads(line) for line in (success / "commands.jsonl").read_text().splitlines()]
        assert [row["response"] for row in delivered] == ["simulator_accepted", "simulator_accepted", None]
        _, summary, _ = run_case(rail, root, scratch / "acceleration", ["REF 0 0.45 -0.15 0 -0.30 0 0"])
        assert_outcome(summary, "FAULT", "RAIL_ACCELERATION")
        _, summary, _ = run_case(rail, root, scratch / "travel", ["REF 0 -0.5 -0.15 0 -0.10 0 0"])
        assert_outcome(summary, "FAULT", "RAIL_ENVELOPE")
        _, summary, _ = run_case(rail, root, scratch / "direction", ["REF 0 0.45 -0.15 0 0.10 0 0"])
        assert_outcome(summary, "FAULT", "RAIL_VELOCITY_DIRECTION")
        _, summary, _ = run_case(rail, root, scratch / "tracking", ["REF 0 0.1 -0.15 0 -0.01 0 0"])
        assert_outcome(summary, "FAULT", "RAIL_TRACKING_ERROR")
        _, summary, elapsed = run_case(rail, root, scratch / "timeout", [None])
        assert_outcome(summary, "FAULT", "EXTERNAL_TIMEOUT")
        assert elapsed < 4, elapsed
        _, summary, _ = run_case(rail, root, scratch / "disconnect", [], disconnect=True)
        assert_outcome(summary, "FAULT", "EXTERNAL_DISCONNECTED")
    print("external runtime: closed loop, records, deadlines, disconnect, motion checks and replay boundary passed")


if __name__ == "__main__":
    main(*(Path(arg).resolve() for arg in sys.argv[1:4]))
