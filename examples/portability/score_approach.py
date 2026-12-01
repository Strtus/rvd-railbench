"""Score the recorded node axes of an X or XY approach using the Python standard library."""

import argparse
import configparser
import csv
import json
import math
from pathlib import Path


def read_rows(path):
    with path.open(encoding="utf-8", newline="") as file:
        return list(csv.DictReader(file))


def vector(row, keys):
    values = tuple(float(row[key]) for key in keys)
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f"nonfinite value in {keys}")
    return values


def score(directory):
    note = json.loads((directory / "rail_node.json").read_text(encoding="utf-8"))
    axes = [axis for axis in "xyz" if note["axis_sources"][axis]["source"] == "physical"]
    if not axes:
        raise ValueError("no node-controlled translation axes")
    config = configparser.ConfigParser()
    with (directory / "configuration.ini").open(encoding="utf-8") as file:
        config.read_file(file)
    target_xyz = [float(v) for v in config["mapping"]["target_m"].split(",")]
    if len(target_xyz) != 3 or not all(math.isfinite(v) for v in target_xyz):
        raise ValueError("invalid rail docking target")
    target = [target_xyz["xyz".index(a)] for a in axes]
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    samples = {}
    for row in read_rows(directory / "sensors.csv"):
        frame = int(row["frame_id"])
        if frame in samples:
            raise ValueError(f"duplicate encoder frame {frame}")
        samples[frame] = row
    commands = read_rows(directory / "bridge_commands.csv")
    acknowledged = {int(row["step"]) for row in commands if row["status"] == "acknowledged"}
    enc_columns = [f"enc_{a}" for a in axes]
    ref_columns = [f"r{a}" for a in axes]
    timestamps, distances, tracking_errors = [], [], []
    previous_step = previous_row = None
    for row in read_rows(directory / "trajectory.csv"):
        frame = int(row["frame_id"])
        if frame < 0:
            continue  # End-of-run markers do not contain a new observation.
        step = int(row["k"])
        if frame not in samples:
            raise ValueError(f"missing encoder frame {frame} for step {step}")
        sample = samples[frame]
        time, = vector(sample, ["t_encoder"])
        if timestamps and (time <= timestamps[-1] or step != previous_step + 1):
            raise ValueError(f"nonconsecutive ticks or non-increasing encoder time at step {step}")
        position = vector(sample, enc_columns)
        timestamps.append(time)
        distances.append(math.dist(position, target))
        if previous_step in acknowledged:
            tracking_errors.append(math.dist(position, vector(previous_row, ref_columns)))
        previous_row, previous_step = row, step
    if len(timestamps) < 2:
        raise ValueError("at least two matched encoder observations are needed")
    area = math.fsum((right_t - left_t) * (left_d + right_d) / 2
                     for left_t, right_t, left_d, right_d in
                     zip(timestamps, timestamps[1:], distances, distances[1:]))
    rms = math.sqrt(math.fsum(e * e for e in tracking_errors) / len(tracking_errors)) if tracking_errors else None
    return {
        "controller_outcome": summary["outcome"], "reason": summary["reason"], "node_backend": note["node_backend"],
        "axes_scored": axes, "axis_evidence": {a: note["axis_evidence"][a] for a in axes},
        "matched_observations": len(timestamps), "observed_seconds": timestamps[-1] - timestamps[0],
        "start_distance_m": distances[0], "last_observed_distance_m": distances[-1],
        "net_approach_m": distances[0] - distances[-1], "distance_integral_m_s": area,
        "acknowledged_commands": len(acknowledged), "tracking_pairs": len(tracking_errors),
        "next_tick_tracking_rms_m": rms,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path, help="recorded node experiment directory")
    args = parser.parse_args()
    try:
        print(json.dumps(score(args.experiment), indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, configparser.Error) as error:
        parser.exit(2, f"Cannot score {args.experiment}: {error}\n")
