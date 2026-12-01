"""Compare measured optical displacement with calibrated encoder displacement on the node clock."""

import argparse
import csv
import json
import math
from bisect import bisect_left
from pathlib import Path
from statistics import fmean, median

from alignment_samples import read_encoders, read_optical
from score import HERE, interpolate, mean_point, read_reference, row_times_matrix


def rms(values):
    return math.sqrt(fmean(value * value for value in values))


def percentile_95(ordered):
    pos = 0.95 * (len(ordered) - 1)
    lo, hi = math.floor(pos), math.ceil(pos)
    return ordered[lo] + (pos - lo) * (ordered[hi] - ordered[lo])


def timing_stats(values):
    """All timing distributions use milliseconds and linearly interpolated percentiles."""
    if not values:
        return None
    ordered = sorted(value * 1000 for value in values)
    return {"min": ordered[0], "median": median(ordered), "p95": percentile_95(ordered), "max": ordered[-1]}


def bracket(samples, times, time):
    i = bisect_left(times, time)
    if i < len(times) and time == times[i]:
        return (samples[i], samples[i]), None
    if i == 0 or i == len(samples):
        return None, "outside_optical_support"
    left, right = samples[i - 1], samples[i]
    if left.block_id != right.block_id:
        return None, "optical_gap_or_invalid_barrier"
    return (left, right), None


def error_stats(pairs):
    if not pairs:
        return None
    errors = [p["residual_mm"] for p in pairs]
    norms = sorted(math.hypot(*v) for v in errors)
    return {"count": len(pairs), "rms_3d_mm": rms(norms), "p95_3d_mm": percentile_95(norms), "max_3d_mm": norms[-1],
            "mean_xyz_mm": mean_point(errors), "rms_xyz_mm": tuple(rms(axis) for axis in zip(*errors))}


def reference_errors(pairs):
    if not pairs:
        return None
    return {key: rms([math.dist(row[key + "_mm"], row["reference_mm"]) for row in pairs])
            for key in ("optical", "encoder")}


def local_origins(optical, encoders, start):
    means = []
    for stream in (optical, encoders):
        baseline = [s for s in stream if start <= s.t < 0]
        if len(baseline) < 3:
            raise ValueError("First segment needs three or more valid stationary baseline samples from each sensor")
        means.append((mean_point([s.xyz for s in baseline]), len(baseline)))
    return means


def to_rail(point, origin, transform, basis):
    # M-space displacement is linear: the frozen world translation cancels after subtracting the baseline.
    delta_mm = [1000 * (a - b) for a, b in zip(point, origin)]
    return row_times_matrix(row_times_matrix(delta_mm, transform), basis)


def read_matrix(calibration, name, size):
    matrix = calibration[name]
    if len(matrix) != size or any(len(row) != size or not all(math.isfinite(v) for v in row) for row in matrix):
        raise ValueError(f"{name} must be a finite {size} by {size} matrix")
    return matrix


def compare(data, max_age_s=0.2, max_gap_s=0.2):
    if any(not math.isfinite(value) or value <= 0 for value in (max_age_s, max_gap_s)):
        raise ValueError("max_age_s and max_gap_s must be finite and positive")
    manifest = json.loads((data / "manifest.json").read_text(encoding="utf-8"))
    if not manifest["segments"]:
        raise ValueError("Manifest has no recorded segments")
    cal = manifest["calibration"]
    # World -> fixed body for row vectors uses R; node -> fixed body uses the transpose of A.
    rotation = [line[:3] for line in read_matrix(cal, "T_W_Chaser_reference", 4)[:3]]
    rail_map = list(zip(*read_matrix(cal, "rail_matrix_M_mm_per_node_mm", 3)))
    basis = read_matrix(cal, "basis_columns_in_M", 3)
    segment_results, pairs = [], []
    for index, seg in enumerate(manifest["segments"]):
        directory = data / seg["id"]
        ref_times, ref_points = read_reference(directory / "reference.csv", seg["offset_node_xy_mm"])
        optical, optical_quality = read_optical(directory / "mocap.csv", max_age_s, max_gap_s=max_gap_s)
        encoders, encoder_quality = read_encoders(directory / "encoders.csv")
        if index == 0:
            (world_origin, n_opt), (node_origin, n_enc) = local_origins(optical, encoders, seg["baseline_start_s"])
            anchor = optical[0]
            first_receipt = seg["t0_elapsed_s"] + anchor.t
            first_source = anchor.source_t
        optical_window = [s for s in optical if 0 <= s.t <= seg["scored_through_s"]]
        times = [s.t for s in optical_window]
        current, excluded = [], {"outside_optical_support": 0, "optical_gap_or_invalid_barrier": 0}
        window_encoders = [s for s in encoders if 0 <= s.t <= seg["scored_through_s"]]
        for sample in window_encoders:
            bounds, reason = bracket(optical_window, times, sample.t)
            if bounds is None:
                excluded[reason] += 1
                continue
            left, right = bounds
            span = right.t - left.t
            factor = (sample.t - left.t) / span if span else 0.0
            interpolated = tuple(a + factor * (b - a) for a, b in zip(left.xyz, right.xyz))
            observed = to_rail(interpolated, world_origin, rotation, basis)
            predicted = to_rail(sample.xyz, node_origin, rail_map, basis)
            current.append({
                "segment": seg["id"], "encoder_seq": sample.seq, "encoder_t_s": sample.t,
                "node_elapsed_s": seg["t0_elapsed_s"] + sample.t,
                "left_frame": left.seq, "right_frame": right.seq,
                "left_receipt_s": left.t, "right_receipt_s": right.t,
                "left_source_elapsed_s": left.source_t, "right_source_elapsed_s": right.source_t,
                "left_snapshot_age_s": left.age, "right_snapshot_age_s": right.age,
                "fraction": factor, "optical_mm": observed, "encoder_mm": predicted,
                "reference_mm": interpolate(ref_times, ref_points, sample.t),
                "residual_mm": tuple(a - b for a, b in zip(observed, predicted)),
            })
        # Independent elapsed clocks share an arbitrary first anchor; the fixed offset is unobservable.
        clock_differences = [(seg["t0_elapsed_s"] + s.t - first_receipt) - (s.source_t - first_source)
                             for s in optical_window]
        segment_results.append({
            "id": seg["id"], "encoder_input_quality": encoder_quality, "optical_input_quality": optical_quality,
            "motion_encoder_samples": len(window_encoders), "paired": len(current), "excluded": excluded,
            "optical_motion_frames": len(optical_window),
            "optical_snapshot_age_ms": timing_stats([s.age for s in optical_window]),
            "elapsed_node_minus_elapsed_camera_ms": timing_stats(clock_differences),
            "optical_bracket_width_ms": timing_stats([p["right_receipt_s"] - p["left_receipt_s"] for p in current]),
            "residual": error_stats(current), "same_time_reference_rms_mm": reference_errors(current),
        })
        pairs.extend(current)
    summary = {
        "schema_version": 1, "experiment": manifest["title"], "date": manifest["acquisition_date_utc"],
        "time_basis": "Optical node receipt time interpolated at native encoder node sample time within each segment.",
        "residual": "Optical rigid-body-origin displacement minus calibrated encoder-predicted displacement in rail XYZ.",
        "clock_difference": "Elapsed node receipt minus elapsed camera source since first retained moving-body frame. "
                            "Absolute camera-to-node offset and one-way latency were not measured.",
        "clock_anchor": {"segment": manifest["segments"][0]["id"], "node_elapsed_s": first_receipt,
                         "camera_source_elapsed_s": first_source},
        "calibration": "Frozen world-to-fixed rotation, local encoder map, then physical rail basis from data/manifest.json.",
        "moving_optical_body": "Target", "motion_axes": ["x", "y"], "reported_translation_axes": ["x", "y", "z"],
        "max_optical_snapshot_age_s": max_age_s, "max_optical_bracket_gap_s": max_gap_s,
        "baseline": {"segment": manifest["segments"][0]["id"], "optical_frames": n_opt, "encoder_samples": n_enc,
                     "optical_world_m": world_origin, "encoder_node_m": node_origin},
        "segments": segment_results, "combined_residual": error_stats(pairs),
        "same_time_reference_rms_mm": reference_errors(pairs),
    }
    return summary, pairs


def write_pairs(path, pairs):
    vectors = ("optical_mm", "encoder_mm", "residual_mm", "reference_mm")
    fields = ["segment", "encoder_seq", "encoder_t_s", "node_elapsed_s", "left_frame", "right_frame",
              "left_receipt_s", "right_receipt_s", "left_source_elapsed_s", "right_source_elapsed_s",
              "left_snapshot_age_s", "right_snapshot_age_s", "fraction"]
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields + [f"{name[:-3]}_{axis}_mm" for name in vectors for axis in "xyz"])
        for pair in pairs:
            writer.writerow([pair[key] for key in fields] + [v for key in vectors for v in pair[key]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=HERE / "data")
    parser.add_argument("--output", required=True, type=Path, help="Destination for sensor-alignment.json and aligned-samples.csv")
    parser.add_argument("--max-optical-age-s", type=float, default=0.2, help="Maximum age of a retained snapshot in seconds")
    parser.add_argument("--max-optical-gap-s", type=float, default=0.2, help="Maximum gap on either optical clock in seconds")
    args = parser.parse_args()
    summary, pairs = compare(args.data, args.max_optical_age_s, args.max_optical_gap_s)
    args.output.mkdir(parents=True, exist_ok=True)
    write_pairs(args.output / "aligned-samples.csv", pairs)
    report = json.dumps(summary, indent=2, allow_nan=False) + "\n"
    (args.output / "sensor-alignment.json").write_text(report, encoding="utf-8")
    print(report, end="")


if __name__ == "__main__":
    main()
