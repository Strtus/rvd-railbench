"""Score the interrupted 500 mm rail experiment using only the Python standard library."""

import argparse
import csv
import json
import math
from bisect import bisect_right
from pathlib import Path
from statistics import fmean

from plot_tracking import write_plot


HERE = Path(__file__).resolve().parent


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        yield from csv.DictReader(stream)


def read_reference(path, offset):
    times, points = [], []
    for row in rows(path):
        times.append(float(row["t_s"]))
        # Positive node Y is physical right. The report uses physical left as +Y.
        points.append((float(row["dx_mm"]) + offset[0], -(float(row["dy_mm"]) + offset[1]), 0.0))
    if len(times) < 2 or any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError(f"{path} needs at least two strictly increasing reference times")
    return times, points


def interpolate(times, points, time):
    if time < times[0] or time > times[-1] + 1e-8:
        raise ValueError(f"No reference at {time:g} s")
    i = min(bisect_right(times, time) - 1, len(times) - 2)
    fraction = min(1.0, (time - times[i]) / (times[i + 1] - times[i]))
    return tuple(a + fraction * (b - a) for a, b in zip(points[i], points[i + 1]))


def mean_point(points):
    return tuple(fmean(column) for column in zip(*points))


def row_times_matrix(vector, matrix):
    return tuple(sum(a * b for a, b in zip(vector, col)) for col in zip(*matrix))


def read_optical(path, world_from_fixed):
    rotation = [row[:3] for row in world_from_fixed[:3]]
    translation = [row[3] for row in world_from_fixed[:3]]
    samples = []
    for row in rows(path):
        if row["body"] == "Target":  # Acquisition name for the moving rigid body
            world_mm = [float(row[f"world_{axis}_m"]) * 1000 for axis in "xyz"]
            delta = [value - origin for value, origin in zip(world_mm, translation)]
            samples.append((float(row["t_s"]), row_times_matrix(delta, rotation)))
    return samples


def path_blocks(points):
    """Group line segments in boxes so thousands of exactly scored frames stay inexpensive."""
    blocks = []
    for i in range(0, len(points) - 1, 64):
        vertices = points[i : i + 65]
        lo = tuple(map(min, zip(*vertices)))
        hi = tuple(map(max, zip(*vertices)))
        spans = []
        for a, b in zip(vertices, vertices[1:]):
            dx, dy, dz = (v - u for u, v in zip(a, b))
            spans.append((a, dx, dy, dz, dx * dx + dy * dy + dz * dz))
        blocks.append((lo, hi, spans))
    return blocks


def nearest_distance_squared(point, blocks):
    candidates = []
    for i, (lo, hi, _) in enumerate(blocks):
        # Every point on these line segments lies in their shared bounding box.
        bound = sum(max(lower - p, 0.0, p - upper) ** 2 for p, lower, upper in zip(point, lo, hi))
        candidates.append((bound, i))
    best = math.inf
    for bound, i in sorted(candidates):
        if bound >= best:
            break
        for (x, y, z), dx, dy, dz, length_squared in blocks[i][2]:
            px, py, pz = point[0] - x, point[1] - y, point[2] - z
            along = (px * dx + py * dy + pz * dz) / length_squared if length_squared else 0.0
            t = min(1.0, max(0.0, along))
            residual = (px - t * dx) ** 2 + (py - t * dy) ** 2 + (pz - t * dz) ** 2
            best = min(best, residual)
    return best


def score(data_dir):
    manifest = json.loads((data_dir / "manifest.json").read_text(encoding="utf-8"))
    calibration = manifest["calibration"]
    first, continuation = manifest["segments"]
    results, traces, hold_positions = [], [], []
    time_errors_squared, path_distances_squared = [], []
    for segment in (first, continuation):
        directory = data_dir / segment["id"]
        times, reference = read_reference(directory / "reference.csv", segment["offset_node_xy_mm"])
        samples = read_optical(directory / "mocap.csv", calibration["T_W_Chaser_reference"])
        if segment is first:
            original_path = reference
            blocks = path_blocks(original_path)
            baseline = [p for t, p in samples if segment["baseline_start_s"] <= t < 0]
            if len(baseline) < 3:
                raise ValueError("First segment needs at least three pre-motion optical frames")
            origin = mean_point(baseline)
        elapsed, observed, expected = [], [], []
        hold = segment["terminal_hold_s"]
        for t, point in samples:
            physical = row_times_matrix([a - b for a, b in zip(point, origin)], calibration["basis_columns_in_M"])
            if 0 <= t <= segment["scored_through_s"]:
                goal = interpolate(times, reference, t)
                time_errors_squared.append(math.dist(physical, goal) ** 2)
                path_distances_squared.append(nearest_distance_squared(physical, blocks))
                elapsed.append(t + segment["t0_elapsed_s"])
                observed.append(physical)
                expected.append(goal)
            if hold and hold[0] - 1e-8 <= t <= hold[1] + 1e-8:
                hold_positions.append(physical)
        if not observed:
            raise ValueError(f"{segment['id']} has no optical frames in the motion window")
        results.append({"id": segment["id"], "status": segment["status"], "motion_frames": len(observed),
                        "t0_elapsed_s": segment["t0_elapsed_s"], "scored_through_s": segment["scored_through_s"]})
        traces.append({"name": segment["id"], "time_s": elapsed, "measured_mm": observed, "reference_mm": expected})
    if len(hold_positions) < 3:
        raise ValueError("Continuation needs at least three optical frames in the terminal hold")
    endpoint = mean_point(hold_positions)
    summary = {
        "experiment": manifest["title"], "date": manifest["acquisition_date_utc"],
        "original_schedule_continuously_completed": False, "segments": results,
        "original_duration_s": first["duration_s"],
        "interruption_s": continuation["t0_elapsed_s"] - first["t0_elapsed_s"] - first["scored_through_s"],
        "motion_frames": len(time_errors_squared), "terminal_hold_frames": len(hold_positions),
        "same_time_position_rms_mm": math.sqrt(fmean(time_errors_squared)),
        "original_path_distance_rms_mm": math.sqrt(fmean(path_distances_squared)),
        "settled_endpoint_error_mm": math.dist(endpoint, original_path[-1]),
        "settled_endpoint_xyz_mm": endpoint, "original_goal_xyz_mm": original_path[-1],
    }
    return summary, traces, original_path, endpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=HERE / "data", help="Directory containing manifest.json")
    parser.add_argument("--output", type=Path, default=Path.cwd(), help="Directory for summary.json and tracking.svg")
    args = parser.parse_args()
    summary, traces, original_path, endpoint = score(args.data)
    args.output.mkdir(parents=True, exist_ok=True)
    text = json.dumps(summary, indent=2, allow_nan=False) + "\n"
    (args.output / "summary.json").write_text(text, encoding="utf-8")
    write_plot(args.output / "tracking.svg", traces, original_path, endpoint)
    print(text, end="")


if __name__ == "__main__":
    main()
