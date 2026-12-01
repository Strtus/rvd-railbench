"""Run and score a short approach on a new loopback X or XY simulator node."""

import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import secrets
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
import time

from rvd_railnode.node import Node, Settings
from rvd_railnode.profile import validate
from rvd_railnode.server import NodeServer, UserStore
from rvd_railnode.sim import SimBackend

from score_approach import read_rows, score


EXAMPLES = Path(__file__).resolve().parent
PERIOD = 0.5
RAMP = 4
STEPS = RAMP + 2  # Two settling ticks at the destination.
POSITION_TOLERANCE_M = 0.001
TRACKING_TOLERANCE_M = 0.002


@contextmanager
def local_node(layout, temporary):
    profile = validate(json.loads((EXAMPLES / f"{layout}-node.json").read_text(encoding="utf-8")))
    if profile["driver"] != "simulator":
        raise ValueError("the approach example requires a simulator profile")
    node = Node(SimBackend(profile, allow_motion=True), Settings.from_profile(profile))
    token = secrets.token_hex(32)
    users = temporary / "users.json"
    users.write_text(json.dumps({"researcher": token}), encoding="utf-8")
    with NodeServer(("127.0.0.1", 0), node, UserStore(users)) as service:
        connection = temporary / "connection.json"
        connection.write_text(json.dumps({"url": f"http://127.0.0.1:{service.server_port}", "token": token}),
                              encoding="utf-8")
        node.start()
        thread = threading.Thread(target=service.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        thread.start()
        try:
            yield connection
        finally:
            service.shutdown()
            thread.join()
            node.close()


def control(endpoint, axes):
    with socket.create_connection(("127.0.0.1", endpoint["port"]), timeout=10) as peer:
        with peer.makefile("rwb", buffering=0) as stream:
            stream.write(f"HELLO {endpoint['token']}\n".encode("ascii"))
            for step in range(STEPS):
                fields = stream.readline().decode("ascii").split()
                if len(fields) != 7 or fields[:2] != ["STATE", str(step)]:
                    raise ValueError(f"expected observation {step}, received {fields}")
                measured = tuple(float(v) for v in fields[4:])
                if step == 0:
                    start = measured
                remaining = max(0, RAMP - step - 1) / RAMP
                reference = [start[i] * remaining if a in axes else measured[i] for i, a in enumerate("xyz")]
                # Set the direction and leave time for the simulator's bounded acceleration.
                velocities = [math.copysign(0.02, r - m) if abs(r - m) > 1e-10 else 0.0
                              for r, m in zip(reference, measured)]
                values = " ".join(f"{v:.12g}" for v in (*reference, *velocities))
                stream.write(f"REF {step} {values}\n".encode("ascii"))
            end = stream.readline().decode("ascii").strip()
            if end != "END COMPLETE MAX_STEPS":
                raise ValueError(f"external runtime ended with {end!r}")


def run(layout, output):
    # The Hill origin is the endpoint. Start the node 12 mm in X and (for XY) 6 mm in Y away.
    target = (17.988, 0.024 if layout == "xy" else 0.03, -0.02)
    with TemporaryDirectory(prefix="rvdlab-approach-") as tmp:
        temporary = Path(tmp)
        extra = temporary / "approach.ini"
        extra.write_text(
            "[mapping]\nscale = 1,1,1\ntarget_m = " + ",".join(map(str, target)) +
            f"\n[controller]\nperiod_s = {PERIOD}\n[simulation]\nstart_hill_m = 0.012,"
            + ("0.006" if layout == "xy" else "0") + ",0\n", encoding="utf-8")
        ready = temporary / "ready.json"
        with local_node(layout, temporary) as connection:
            cmd = [sys.executable, "-m", "rvdlab", "external",
                   "--config", str(EXAMPLES / f"{layout}.ini"), "--config", str(extra),
                   "--axis-sources", str(EXAMPLES / f"{layout}.axes.json"), "--node", str(connection),
                   "--name", f"loopback-{layout}-approach", "--ready-file", str(ready),
                   "--profiles", str(temporary / "profiles"), "--experiments", str(output.resolve()),
                   "--max-steps", str(STEPS)]
            with subprocess.Popen(cmd) as process:
                try:
                    deadline = time.monotonic() + 15
                    while not ready.is_file():
                        if process.poll() is not None or time.monotonic() >= deadline:
                            raise RuntimeError("external session did not start")
                        time.sleep(0.02)
                    endpoint = json.loads(ready.read_text(encoding="utf-8"))
                    control(endpoint, layout)
                    if process.wait(timeout=10) != 0:
                        raise RuntimeError("external runtime failed")
                finally:
                    if process.poll() is None:
                        process.terminate()
                        process.wait(timeout=10)
    directory = Path(endpoint["experiment_dir"])
    result = score(directory)
    final_frame = read_rows(directory / "trajectory.csv")[-1]["frame_id"]
    last = next((row for row in read_rows(directory / "sensors.csv") if row["frame_id"] == final_frame), None)
    if last is None:
        raise ValueError(f"missing final encoder measurement for frame {final_frame}")
    result["final_error_m"] = {a: float(last[f"enc_{a}"]) - target["xyz".index(a)] for a in layout}
    result["passed"] = (
        result["controller_outcome"] == "COMPLETE" and result["node_backend"] == "simulator"
        and result["axes_scored"] == list(layout) and result["matched_observations"] == STEPS + 1
        and result["tracking_pairs"] == result["acknowledged_commands"] == STEPS
        and result["last_observed_distance_m"] <= POSITION_TOLERANCE_M
        and result["next_tick_tracking_rms_m"] <= TRACKING_TOLERANCE_M
        and result["net_approach_m"] >= 0.011
    )
    report = directory.with_suffix(".score.json")
    report.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    rms = result["next_tick_tracking_rms_m"]
    tracking = f"{1000 * rms:.3f} mm" if rms is not None else "unavailable"
    print(f"{layout.upper()} {'PASS' if result['passed'] else 'FAIL'} | "
          f"end error {1000 * result['last_observed_distance_m']:.3f} mm | "
          f"tracking RMS {tracking} | {report}")
    return result["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=("x", "xy"), default="xy")
    parser.add_argument("--output", type=Path, default=Path("out/approaches"))
    args = parser.parse_args()
    sys.exit(0 if run(args.layout, args.output) else 1)
