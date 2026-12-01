"""Portable, allowlisted configuration of the built-in node backends."""

from __future__ import annotations

import copy
import hashlib
import json
import re
from typing import Any

from .profile import AXES, TIMINGS, validate

_COMMON_FIELDS = ("max_speed", "tolerance", "motion", "hold", "park", "park_speed")
_SIM_FIELDS = ("minimum", "maximum", "start", "acceleration", "resolution")
_MODBUS_FIELDS = (
    "type", "scale", "zero", "min_count", "max_count",
    "target_d", "speed_d", "encoder_d", "stop_m",
    "quickstop_m", "pending_d", "sample_count_d", "ready",
)


def _select(data: dict, keys: tuple[str, ...]) -> dict:
    return {key: copy.deepcopy(data[key]) for key in keys if key in data}


def profile_snapshot(profile: dict[str, Any], *, hashed_tracker_ids: bool = False) -> dict[str, Any]:
    """Capture calibration, register mappings and motion limits. Endpoints and credentials stay local."""
    axes = {}
    for axis in AXES:
        if axis not in profile["axes"]:
            continue
        spec = profile["axes"][axis]
        fields = _SIM_FIELDS
        if profile["driver"] == "modbus":
            bits = ("start_m",) if spec["type"] == "pulse" else ("enable_m", "enabled_d", "closed_d")
            fields = _MODBUS_FIELDS + bits
        axes[axis] = _select(spec, _COMMON_FIELDS + fields)
    snapshot = {"schema_version": 1, "driver": profile["driver"], **_select(profile, TIMINGS), "axes": axes}
    if profile["driver"] == "modbus":
        snapshot["modbus"] = _select(profile["modbus"], ("unit", "d_base", "m_base", "d_stride", "word_order",
                                                        "timeout_s"))
        if "interlock" in profile:
            snapshot["interlock"] = _select(profile["interlock"], ("identity", "emergency_m"))
    if "mocap" in profile:
        mocap = profile["mocap"]
        public = _select(mocap, ("driver", "max_age_s", "max_repeat_s", "reconnect_after_s"))
        trackers = {}
        for name, spec in mocap["trackers"].items():
            if hashed_tracker_ids:
                if re.fullmatch("[0-9a-f]{64}", name) is None:
                    raise ValueError("invalid tracker identifier")
                identifier = name
            else:
                identifier = hashlib.sha256(name.encode("utf-8")).hexdigest()
            tracker = _select(spec, ("sensor",))
            if "to_rail" in spec:
                tracker["to_rail"] = _select(spec["to_rail"], ("matrix", "offset"))
            trackers[identifier] = tracker
        snapshot["mocap"] = {**public, "trackers": trackers}
    return snapshot


def profile_digest(snapshot: dict[str, Any]) -> str:
    data = json.dumps(snapshot, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(data).hexdigest()


def verified_snapshot(snapshot: Any, digest: Any, backend: str) -> bool:
    """Only accept the public schema. Never archive opaque data returned in a capability."""
    if not isinstance(snapshot, dict) or not isinstance(digest, str) or snapshot.get("driver") != backend:
        return False
    try:
        parsed = copy.deepcopy(snapshot)
        for section in ("modbus", "mocap"):
            if section in parsed:
                parsed[section]["host"] = "redacted"
        safe = profile_snapshot(validate(parsed), hashed_tracker_ids=True)
        return safe == snapshot and profile_digest(safe) == digest
    except (AttributeError, KeyError, OverflowError, TypeError, ValueError):
        return False
