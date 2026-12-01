"""Run and score a short approach on a new loopback X or XY simulator node."""

import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import secrets
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
import time

from rvd_railnode.backend import create
from rvd_railnode.node import Node, Settings
from rvd_railnode.server import NodeServer, UserStore
from rvdlab.external_client import run_controller

import controller
from score_approach import read_rows, score


EXAMPLES = Path(__file__).resolve().parent
POSITION_TOLERANCE_M = 0.001
TRACKING_TOLERANCE_M = 0.002
SIMULATORS = {"independent": "simulator", "coordinated": "coordinated-simulator", "corexy": "corexy-simulator"}


@contextmanager
def local_node(layout, architecture, temporary):
    filename = f"{layout}-node.json" if architecture == "independent" else f"{layout}-{architecture}-node.json"
    profile = json.loads((EXAMPLES / filename).read_text(encoding="utf-8"))
    if profile["driver"] != SIMULATORS[architecture]:
        raise ValueError(f"this example requires the {SIMULATORS[architecture]} simulator")
    node = Node(create(profile, allow_motion=True), Settings.from_profile(profile))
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


def run(layout, output, architecture="independent"):
    if layout not in ("x", "xy") or architecture not in SIMULATORS:
        raise ValueError("unknown layout or motion architecture")
    if layout == "x" and architecture != "independent":
        raise ValueError("the coordinated and CoreXY simulators require the XY layout")
    parameter_file = EXAMPLES / "parameters.json"
    parameters = json.loads(parameter_file.read_text(encoding="utf-8"))
    for key, minimum in (("ramp_steps", 1), ("settling_steps", 0)):
        if type(parameters[key]) is not int or parameters[key] < minimum:
            raise ValueError(f"{key} must be an integer of at least {minimum}")
    for key in ("period_s", "speed_m_s"):
        value = parameters[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be a finite positive number")
    steps = parameters["ramp_steps"] + parameters["settling_steps"]
    law = controller.ApproachController(layout, parameters)
    # The Hill origin is the endpoint. Start the node 12 mm in X and (for XY) 6 mm in Y away.
    target = (17.988, 0.024 if layout == "xy" else 0.03, -0.02)
    with TemporaryDirectory(prefix="rvdlab-approach-") as tmp:
        temporary = Path(tmp)
        extra = temporary / "approach.ini"
        extra.write_text(
            "[mapping]\nscale = 1,1,1\ntarget_m = " + ",".join(map(str, target)) +
            f"\n[controller]\nperiod_s = {parameters['period_s']}\n[simulation]\nstart_hill_m = 0.012,"
            + ("0.006" if layout == "xy" else "0") + ",0\n", encoding="utf-8")
        ready = temporary / "ready.json"
        with local_node(layout, architecture, temporary) as connection:
            cmd = [sys.executable, "-m", "rvdlab", "external",
                   "--config", str(EXAMPLES / f"{layout}.ini"), "--config", str(extra),
                   "--axis-sources", str(EXAMPLES / f"{layout}.axes.json"), "--node", str(connection),
                   "--name", f"loopback-{layout}-approach", "--ready-file", str(ready),
                   "--controller-version", controller.VERSION, "--controller-file", str(EXAMPLES / "controller.py"),
                   "--parameters-file", str(parameter_file),
                   "--profiles", str(temporary / "profiles"), "--experiments", str(output.resolve()),
                   "--max-steps", str(steps)]
            with subprocess.Popen(cmd) as process:
                try:
                    deadline = time.monotonic() + 15
                    while not ready.is_file():
                        if process.poll() is not None or time.monotonic() >= deadline:
                            raise RuntimeError("external session did not start")
                        time.sleep(0.02)
                    endpoint = json.loads(ready.read_text(encoding="utf-8"))
                    try:
                        outcome, reason = run_controller(ready, law)
                    finally:
                        # END comes from rail_main. The launcher still needs to close the bridge and seal its logs.
                        exit_code = process.wait(timeout=10)
                    if (outcome, reason) != ("COMPLETE", "MAX_STEPS"):
                        raise RuntimeError(f"external runtime ended with {outcome} {reason}")
                    if exit_code != 0:
                        raise RuntimeError(f"external launcher exited with code {exit_code}")
                finally:
                    if process.poll() is None:
                        process.terminate()
                        try:
                            process.wait(timeout=2)
                        except subprocess.TimeoutExpired:
                            process.kill()
    directory = Path(endpoint["experiment_dir"])
    result = score(directory)
    result["architecture"] = architecture
    final_frame = read_rows(directory / "trajectory.csv")[-1]["frame_id"]
    last = next((row for row in read_rows(directory / "sensors.csv") if row["frame_id"] == final_frame), None)
    if last is None:
        raise ValueError(f"missing final encoder measurement for frame {final_frame}")
    result["final_error_m"] = {a: float(last[f"enc_{a}"]) - target["xyz".index(a)] for a in layout}
    result["passed"] = (
        result["controller_outcome"] == "COMPLETE" and result["node_backend"] == SIMULATORS[architecture]
        and all(result["axis_evidence"][a] == "simulated" for a in layout)
        and result["axes_scored"] == list(layout) and result["matched_observations"] == steps + 1
        and result["tracking_pairs"] == result["acknowledged_commands"] == steps
        and result["last_observed_distance_m"] <= POSITION_TOLERANCE_M
        and result["next_tick_tracking_rms_m"] <= TRACKING_TOLERANCE_M
        and result["net_approach_m"] >= 0.011
    )
    report = directory.with_suffix(".score.json")
    report.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    rms = result["next_tick_tracking_rms_m"]
    tracking = f"{1000 * rms:.3f} mm" if rms is not None else "unavailable"
    print(f"{layout.upper()} {architecture} {'PASS' if result['passed'] else 'FAIL'} | "
          f"end error {1000 * result['last_observed_distance_m']:.3f} mm | "
          f"tracking RMS {tracking} | {report}")
    return result["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=("x", "xy"), default="xy")
    parser.add_argument("--architecture", choices=SIMULATORS, default="independent")
    parser.add_argument("--output", type=Path, default=Path("out/approaches"))
    args = parser.parse_args()
    if args.layout == "x" and args.architecture != "independent":
        parser.error("--architecture coordinated or corexy requires --layout xy")
    sys.exit(0 if run(args.layout, args.output, args.architecture) else 1)
