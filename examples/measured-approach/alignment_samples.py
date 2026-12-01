"""Read position observations on the segment's node clock for offline alignment."""

import csv
import math
from bisect import bisect_right
from dataclasses import dataclass, replace
from pathlib import Path


@dataclass(frozen=True)
class Sample:
    """Accepted translation in metres. Interpolate only within a single block."""

    seq: int
    t: float
    xyz: tuple[float, float, float]
    source_t: float | None
    age: float | None
    valid: bool
    block_id: int


def _number(row, column, reasons, *, integer=False):
    value = row.get(column)
    if value is None or not value.strip():
        reasons.add("missing")
        return None
    try:
        if integer:
            number = int(value)
            if number < 0:
                reasons.add("malformed")
            return number
        number = float(value)
    except ValueError:
        reasons.add("malformed")
        return None
    if not math.isfinite(number):
        reasons.add("nonfinite")
        return None
    return number


def _check_flags(row, reasons):
    for key in ("valid", "ok"):
        if key in row:
            flag = (row[key] or "").strip().lower()
            if not flag:
                reasons.add("missing")
            elif flag in {"false", "0"}:
                reasons.add("flagged_invalid")
            elif flag not in {"true", "1"}:
                reasons.add("malformed")


def _read(path, *, body, max_age_s, max_gap_s):
    optical = body is not None
    if not math.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError("max_gap_s must be positive and finite")
    if optical and (not math.isfinite(max_age_s) or max_age_s < 0):
        raise ValueError("max_age_s must be nonnegative and finite")
    id_col = "frame" if optical else "seq"
    xyz_cols = [f"world_{axis}_m" if optical else f"{axis}_m" for axis in "xyz"]
    required = {id_col, "t_s", *xyz_cols}
    if optical:
        required.update(("body", "source_elapsed_s", "age_s"))
    counts = dict.fromkeys((
        "rows", "accepted", "rejected", "invalid", "flagged_invalid", "stale",
        "negative_age", "missing", "nonfinite", "malformed", "duplicate_seq",
        "duplicate_time", "duplicate_source_time", "repeated_snapshot", "backward_seq",
        "backward_time", "backward_source_time", "large_gaps", "node_gaps",
        "source_gaps", "blocks",
    ), 0)
    samples = []
    # Compare clocks and sequence numbers with accepted observations. An invalid
    # row cannot advance a clock watermark or discard the rest of a good stream.
    seen = {"seq": set(), "time": set(), "source_time": set()}
    interrupted = False
    late_invalid_times = []
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path} is missing columns: {', '.join(sorted(missing))}")
        for row in reader:
            reasons = set()
            if optical:
                name = (row["body"] or "").strip()
                if name and name != body:
                    continue
                if not name:
                    reasons.add("missing")
            counts["rows"] += 1
            _check_flags(row, reasons)
            seq = _number(row, id_col, reasons, integer=True)
            t = _number(row, "t_s", reasons)
            xyz = tuple(_number(row, key, reasons) for key in xyz_cols)
            src = _number(row, "source_elapsed_s", reasons) if optical else None
            age = _number(row, "age_s", reasons) if optical else None
            if age is not None:
                if age < 0:
                    reasons.add("negative_age")
                elif age > max_age_s:
                    reasons.add("stale")

            previous = samples[-1] if samples else None
            repeated = bool(previous and not reasons and seq == previous.seq and
                            t == previous.t and src == previous.source_t and xyz == previous.xyz)
            values = {"seq": seq, "time": t}
            if optical:
                values["source_time"] = src
            if previous:
                earlier = {"seq": previous.seq, "time": previous.t, "source_time": previous.source_t}
                for key, value in values.items():
                    if value is None:
                        continue
                    if value in seen[key]:
                        reasons.add(f"duplicate_{key}")
                    if value < earlier[key]:
                        reasons.add(f"backward_{key}")
            if reasons:
                counts["rejected"] += 1
                for reason in reasons:
                    counts[reason] += 1
                if repeated:
                    # A fresh poll may return the very same frame with a new age.
                    counts["repeated_snapshot"] += 1
                else:
                    counts["invalid"] += 1
                    interrupted = True
                    if previous and t is not None and t < previous.t:
                        late_invalid_times.append(t)
                continue

            block = 0
            if previous:
                node_gap = t - previous.t > max_gap_s
                source_gap = optical and src - previous.source_t > max_gap_s
                counts["node_gaps"] += node_gap
                counts["source_gaps"] += source_gap
                counts["large_gaps"] += node_gap or source_gap
                block = previous.block_id + int(interrupted or node_gap or source_gap)
            samples.append(Sample(seq, t, xyz, src, age, True, block))
            for key, value in values.items():
                seen[key].add(value)
            interrupted = False
    if late_invalid_times:
        # A rejected row can arrive after both ends of the interval it invalidates.
        times = [sample.t for sample in samples]
        cuts = {bisect_right(times, time) for time in late_invalid_times}
        block = 0
        previous_original = 0
        for i, sample in enumerate(samples):
            if i and (i in cuts or sample.block_id != previous_original):
                block += 1
            previous_original = sample.block_id
            if sample.block_id != block:
                samples[i] = replace(sample, block_id=block)
    counts["accepted"] = len(samples)
    counts["blocks"] = samples[-1].block_id + 1 if samples else 0
    return samples, counts


def read_optical(path, max_age_s, body="Target", *, max_gap_s=0.25):
    """Read one body's valid world XYZ, with node receipt time in t.

    age_s measures elapsed time between receipt at the node and the poll that
    took the snapshot. Camera transport latency is unknown. source_t is the
    camera's source_elapsed_s. A long gap in either clock starts a new block.
    This position comparison uses only translation. An explicit invalid flag
    rejects the observation; quaternion components are outside this check.

    Missing values, stale samples, clock/sequence regressions and conflicting
    duplicates split blocks in acquisition order. Repeated polls of the same
    valid observation are counted once. Unchanged XYZ with advancing clocks
    remains valid. Reason counts can overlap for a single rejected row.
    """
    if not isinstance(body, str) or not body.strip():
        raise ValueError("body must name an optical rigid body")
    return _read(path, body=body, max_age_s=max_age_s, max_gap_s=max_gap_s)


def read_encoders(path, *, max_gap_s=0.5):
    """Read valid node XYZ in metres, using the encoder's own node sample time.

    The encoder CSV has no camera clock or snapshot age. Optional valid and
    ok fields on either CSV accept true/false or 1/0. The shipped CSVs already
    contain unique valid observations. Rejected rows and large timestamp gaps
    separate blocks, except for an exact repeat of the latest valid sample.
    """
    return _read(path, body=None, max_age_s=None, max_gap_s=max_gap_s)
