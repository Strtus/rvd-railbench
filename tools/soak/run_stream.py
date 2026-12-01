"""Exercise the HTTP rail node and TCP Modbus emulator for a specified wall-clock duration."""

from __future__ import annotations

import argparse
from collections import Counter
import copy
import csv
import json
import math
import os
from pathlib import Path
import secrets
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "node"), str(ROOT / "node/tests")]
from emulated_profile import PROFILE
from plc_emulator import PlcEmulator
from rvd_railnode.client import NodeClient
from rvd_railnode.node import Node, Settings
from rvd_railnode.plc import PlcBackend
from rvd_railnode.server import Handler, NodeServer, UserStore


class SoakClient(NodeClient):
    heartbeats = 0

    def request(self, method, path, body=None, timeout=None):
        reply = super().request(method, path, body, timeout)
        if path == "/v1/heartbeat":
            self.heartbeats += 1
        return reply


class ObservedHandler(Handler):
    """Count parsed request lines and headers, including requests later rejected by the node."""

    def handle(self):
        self.parsed_on_socket = 0
        with self.server.observation_lock:
            self.server.active_handlers += 1
            self.server.peak_active_handlers = max(self.server.peak_active_handlers, self.server.active_handlers)
        try:
            super().handle()
        finally:
            with self.server.observation_lock:
                self.server.active_handlers -= 1

    def parse_request(self):
        if not super().parse_request():
            return False
        route = f"{self.command} {self.path.partition('?')[0]}"
        with self.server.observation_lock:
            self.server.routes[route] += 1
            if self.parsed_on_socket:
                self.server.reused_requests += 1
        self.parsed_on_socket += 1
        return True


class ObservedServer(NodeServer):
    def __init__(self, *args):
        super().__init__(*args)
        self.RequestHandlerClass = ObservedHandler
        self.observation_lock = threading.Lock()
        self.routes = Counter()
        self.reused_requests = self.active_handlers = self.peak_active_handlers = 0

    def metrics(self):
        with self.observation_lock:
            return {"accepted_tcp_connections": self.tcp_connections_accepted,
                    "parsed_requests": sum(self.routes.values()), "reused_requests": self.reused_requests,
                    "peak_active_handlers": self.peak_active_handlers, "requests_by_route": dict(self.routes)}


MEASURES = ("schedule_lag_s", "fresh_request_s", "node_read_s", "sample_age_at_client_s",
            "command_ack_s", "node_receive_to_applied_s", "cycle_s")
FIELDS = ("slot", "scheduled_s", "sample_seq", "sample_seq_delta", "x_m", "z_m", "x_target_m",
          "z_target_m", "ack_seq", *MEASURES, "error_stage", "error")


def distribution(values):
    if not values:
        return {"count": 0}
    ordered = sorted(values)
    result = {"count": len(values), "min": ordered[0], "max": ordered[-1]}
    for p in (50, 95, 99):
        result[f"p{p}"] = ordered[math.ceil(p / 100 * len(ordered)) - 1]
    return result


def wait_until_elapsed(start, elapsed):
    # A timed wait may finish before the node's monotonic clock reaches the requested tick.
    while (remaining := elapsed - (time.monotonic() - start)) > 0:
        time.sleep(remaining)


def stream(client, report, writer, output, duration, period):
    """Schedule against one monotonic origin. Never send a burst to catch up missed slots."""
    watchdog = max(0.5, period * 1.8)
    client.acquire("stream", ["x", "z"], period_s=period, timeout_s=watchdog, heartbeat_s=0.25)
    start = time.monotonic()
    report["stream_started_monotonic_s"] = start
    previous = None
    timings = {name: [] for name in MEASURES}
    seq_deltas = []
    slot = 0
    try:
        while slot < report["planned_cycles"]:
            wait_until_elapsed(start, slot * period)
            now = time.monotonic()
            current = math.floor((now - start) / period)
            if current > slot:
                skipped = min(current, report["planned_cycles"]) - slot
                report["missed_schedule_slots"] += skipped
                slot += skipped
                if slot == report["planned_cycles"]:
                    break
            scheduled = slot * period
            tick = time.monotonic()
            row = {"slot": slot, "scheduled_s": scheduled, "schedule_lag_s": tick - (start + scheduled)}
            report["attempted_cycles"] += 1
            stage = "fresh_state"
            try:
                state = client.state(fresh=True)
                measured = time.monotonic()
                stage = "sample_check"
                encoder = state["sensors"]["encoders"]
                if state["fault"] or not encoder["ok"]:
                    raise RuntimeError(state["fault"] or encoder["error"])
                seq = encoder["seq"]
                row.update(sample_seq=seq, x_m=state["position"]["x"], z_m=state["position"]["z"],
                           fresh_request_s=measured - tick, node_read_s=encoder["read_s"],
                           sample_age_at_client_s=measured - encoder["sample_time"])
                if previous is not None:
                    row["sample_seq_delta"] = seq - previous
                    seq_deltas.append(seq - previous)
                    if seq <= previous:
                        raise RuntimeError("fresh poll sequence did not increase")
                previous = seq
                wave = math.sin(2 * math.pi * scheduled / 6)
                target = {"x": 0.1 + 0.008 * wave, "z": 0.1 - 0.002 * wave}
                row.update(x_target_m=target["x"], z_target_m=target["z"])
                stage = "setpoint"
                report["setpoints_attempted"] += 1
                sent = time.monotonic()
                ack = client.setpoint(target, {"x": 0.05, "z": 0.012}, sample_time=encoder["sample_time"],
                                      deadline=start + scheduled + period, watchdog_deadline=sent + watchdog * 0.95)
                received = time.monotonic()
                stage = "ack_check"
                row.update(ack_seq=ack["accepted_seq"], command_ack_s=received - sent,
                           node_receive_to_applied_s=ack["t_applied"] - ack["t_received"],
                           cycle_s=received - tick)
                if ack["accepted_seq"] != report["acknowledged_cycles"] + 1:
                    raise RuntimeError("unexpected ACK sequence")
                report["acknowledged_cycles"] += 1
                if received > start + scheduled + period:
                    report["late_acknowledgments"] += 1
            except Exception as exc:
                row["error_stage"] = stage
                row["error"] = f"{type(exc).__name__}: {exc}"
                raise
            finally:
                writer.writerow(row)
                output.flush()
                for name in MEASURES:
                    if name in row:
                        timings[name].append(row[name])
            slot += 1
        wait_until_elapsed(start, duration)
        final_state = client.state()
        report["final_stream_fault"] = final_state["fault"]
        if not final_state["control"] or final_state["fault"] or client.heartbeat_error:
            raise RuntimeError(f"stream ended unexpectedly: {final_state['reason']}, {client.heartbeat_error}")
    finally:
        end = time.monotonic()
        report["stream_ended_monotonic_s"] = end
        report["stream_elapsed_wall_s"] = end - start
        report["timing_seconds"] = {name: distribution(values) for name, values in timings.items()}
        report["sample_seq_delta"] = distribution(seq_deltas)
        report["extra_node_polls_between_observations"] = sum(max(0, delta - 1) for delta in seq_deltas)
        report["heartbeat_acknowledgments"] = client.heartbeats


def run(directory, duration, period):
    directory.mkdir(parents=True, exist_ok=False)
    begin = time.monotonic()
    report = {"status": "failed", "duration_requested_s": duration, "period_s": period,
              "planned_cycles": math.ceil(duration / period), "attempted_cycles": 0, "acknowledged_cycles": 0,
              "setpoints_attempted": 0,
              "missed_schedule_slots": 0, "late_acknowledgments": 0,
              "path": "loopback HTTP node -> loopback TCP Modbus emulator (X pulse, Z servo)",
              "sample_source": "node poll sequence and read-start time; additional polls are not dropped PLC frames",
              "timing_source": "one host monotonic clock; node apply time means command call completed",
              "clock": {"implementation": time.get_clock_info("monotonic").implementation,
                        "resolution_s": time.get_clock_info("monotonic").resolution}}
    server = None
    try:
        profile = copy.deepcopy(PROFILE)
        with tempfile.TemporaryDirectory() as tmp, PlcEmulator(profile, {"x": 1000, "z": 60000}) as plc:
            profile["modbus"].update(host="127.0.0.1", port=plc.port, timeout_s=0.5)
            node = Node(PlcBackend(profile, allow_motion=True), Settings(poll_s=0.05))
            token = secrets.token_urlsafe(36)
            users = Path(tmp) / "users.json"
            users.write_text(json.dumps({"soak": token}), encoding="utf-8")
            with ObservedServer(("127.0.0.1", 0), node, UserStore(users)) as server:
                serving = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
                node.start()
                serving.start()
                try:
                    with SoakClient(f"http://127.0.0.1:{server.server_port}", token) as client:
                        client.state(fresh=True)
                        with (directory / "cycles.csv").open("x", encoding="utf-8", newline="") as output:
                            writer = csv.DictWriter(output, fieldnames=FIELDS)
                            writer.writeheader()
                            stream(client, report, writer, output, duration, period)
                        client.release()
                        released = client.state(fresh=True)
                    report["lease_released"] = released["control"] is None and not released["armed"]
                    report["final_positions_m"] = released["position"]
                    report["modbus_tcp_requests"] = plc.requests
                    report["servo_disabled_and_brake_closed"] = plc.get_d(23) == 0 and plc.get_d(24) == 1
                    if not report["lease_released"] or not report["servo_disabled_and_brake_closed"] or released["fault"]:
                        raise RuntimeError(f"unexpected post-release state: {released['state']}, {released['fault']}")
                finally:
                    server.shutdown()
                    serving.join()
                    node.close()
        if report["missed_schedule_slots"] or report["late_acknowledgments"]:
            raise RuntimeError("one or more stream slots missed their scheduled deadline")
        report["status"] = "passed"
    except (Exception, KeyboardInterrupt) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        if server is not None:
            report["http_server"] = server.metrics()
        report["total_wall_s"] = time.monotonic() - begin
        report["unattempted_cycles"] = report["planned_cycles"] - report["attempted_cycles"]
        report["cycles_without_confirmed_ack"] = report["attempted_cycles"] - report["acknowledged_cycles"]
        report["setpoints_without_confirmed_ack"] = report["setpoints_attempted"] - report["acknowledged_cycles"]
        (directory / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration-s", type=float, default=600)
    parser.add_argument("--period-s", type=float, default=0.2)
    parser.add_argument("--output", type=Path, required=True, help="new directory for cycles.csv and summary.json")
    args = parser.parse_args(argv)
    if not math.isfinite(args.duration_s) or args.duration_s <= 0 or not 0.01 <= args.period_s <= 1.5:
        parser.error("duration must be finite and positive; period must be in [0.01, 1.5] seconds")
    # The CLI communicates only with the servers it just created, including on hosts with an HTTP proxy.
    os.environ["no_proxy"] = "127.0.0.1"
    try:
        result = run(args.output, args.duration_s, args.period_s)
    except OSError as exc:
        parser.exit(2, f"{exc}\n")
    print(f"{result['status']}: {result['acknowledged_cycles']}/{result['planned_cycles']} ACKs; {args.output}")
    if "error" in result:
        print(result["error"], file=sys.stderr)
    return 0 if result["status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
