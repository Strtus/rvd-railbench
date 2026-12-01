"""Public node profiles that a client can verify without loading site drivers."""

from __future__ import annotations

import copy
import hashlib
import json
import math
import re
from collections.abc import Mapping
from typing import Any

from .drivers import is_driver_name
from .profile import AXES, LINEAR, TIMINGS, Axis, validate_builtin_snapshot

_COMMON_FIELDS = ("max_speed", "tolerance", "motion", "hold", "park", "park_speed")
_SIM_FIELDS = ("minimum", "maximum", "start", "acceleration", "resolution")
_MODBUS_FIELDS = (
    "type", "scale", "zero", "min_count", "max_count",
    "target_d", "speed_d", "encoder_d", "stop_m",
    "quickstop_m", "pending_d", "sample_count_d", "ready",
)
_PUBLIC_AXIS_FIELDS = {"unit", "minimum", "maximum", "min_speed", "max_speed", "resolution", "tolerance",
                       "motion", "hold", "park", "park_speed"}
_SIMULATED_DRIVERS = ("coordinated-simulator", "corexy-simulator")
_MOTOR_FIELDS = ("minimum", "maximum", "max_speed", "acceleration")


def _select(data: dict, keys: tuple[str, ...]) -> dict:
    return {key: copy.deepcopy(data[key]) for key in keys if key in data}


def _finite(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def _valid_public_axes(snapshot: dict) -> bool:
    """Version 2 contains only typed SI limits and timings, regardless of the installed driver."""
    axes = snapshot.get("axes")
    if not isinstance(axes, dict) or not axes or set(axes) - set(AXES):
        return False
    for key in TIMINGS:
        if key in snapshot and not (_finite(snapshot[key]) and snapshot[key] > 0):
            return False
    for name, axis in axes.items():
        if not isinstance(axis, dict) or set(axis) != _PUBLIC_AXIS_FIELDS:
            return False
        if axis["unit"] != ("m" if name in LINEAR else "rad"):
            return False
        if type(axis["motion"]) is not bool or type(axis["hold"]) is not bool:
            return False
        if not all(_finite(axis[k]) for k in ("minimum", "maximum", "min_speed", "max_speed", "resolution", "tolerance")):
            return False
        if not (axis["minimum"] < axis["maximum"] and 0 <= axis["min_speed"] <= axis["max_speed"]
                and axis["max_speed"] > 0 and axis["resolution"] > 0 and axis["tolerance"] > 0):
            return False
        park, speed = axis["park"], axis["park_speed"]
        if park is None:
            if speed is not None:
                return False
        elif not (axis["hold"] and _finite(park) and axis["minimum"] <= park <= axis["maximum"]
                  and _finite(speed) and axis["min_speed"] <= speed <= axis["max_speed"] and speed > 0):
            return False
    return True


def _valid_driver_snapshot(snapshot: dict) -> bool:
    driver = snapshot["driver"]
    fields = {"schema_version", "driver", "axes", "device_kind", *TIMINGS}
    if driver in _SIMULATED_DRIVERS:
        fields.add("simulation")
    if driver == "corexy-simulator":
        fields.add("motors")
    if set(snapshot) - fields or not _valid_public_axes(snapshot):
        return False
    if "device_kind" in snapshot:
        if snapshot["device_kind"] not in ("physical", "simulated"):
            return False
        if driver in _SIMULATED_DRIVERS and snapshot["device_kind"] != "simulated":
            return False
    if driver in _SIMULATED_DRIVERS:
        axes = snapshot["axes"]
        simulation = snapshot.get("simulation")
        if not isinstance(simulation, dict) or set(simulation) != set(axes):
            return False
        for name, values in simulation.items():
            if not isinstance(values, dict) or set(values) - {"start", "acceleration"}:
                return False
            if "start" in values and not (_finite(values["start"])
                                         and axes[name]["minimum"] <= values["start"] <= axes[name]["maximum"]):
                return False
            if "acceleration" in values and not (_finite(values["acceleration"]) and values["acceleration"] > 0):
                return False
    if driver == "coordinated-simulator" and any(axis["hold"] for axis in snapshot["axes"].values()):
        return False
    if driver == "corexy-simulator":
        from .corexy import validate_profile as validate_corexy

        motors = snapshot.get("motors")
        if not isinstance(motors, dict) or any(not isinstance(motor, dict) or set(motor) != set(_MOTOR_FIELDS)
                                               for motor in motors.values()):
            return False
        specs = {name: {**{k: v for k, v in axis.items() if v is not None}, **snapshot["simulation"][name]}
                 for name, axis in snapshot["axes"].items()}
        validate_corexy({"axes": specs, "motors": motors})
    return True


def profile_snapshot(profile: dict[str, Any], *, public_axes: Mapping[str, Axis] | None = None,
                     hashed_tracker_ids: bool = False) -> dict[str, Any]:
    """Capture calibration, register mappings and motion limits. Endpoints and credentials stay local."""
    driver = profile["driver"]
    if "device_kind" in profile and profile["device_kind"] not in ("simulated", "physical"):
        raise ValueError("invalid public device kind")
    if driver in ("simulator", *_SIMULATED_DRIVERS) and profile.get("device_kind") == "physical":
        raise ValueError("a simulator cannot declare a physical device")
    if driver not in ("simulator", "modbus"):
        if not is_driver_name(driver) or public_axes is None:
            raise ValueError("a public driver profile needs a driver ID and normalized axes")
        axes = {name: Axis.describe(axis) for name, axis in public_axes.items()}
        snapshot = {"schema_version": 2, "driver": driver, "axes": axes, **_select(profile, (*TIMINGS, "device_kind"))}
        if driver in _SIMULATED_DRIVERS:
            snapshot["simulation"] = {name: _select(profile["axes"][name], ("start", "acceleration"))
                                      for name in axes}
        if driver == "corexy-simulator":
            snapshot["motors"] = {name: _select(profile["motors"][name], _MOTOR_FIELDS) for name in ("a", "b")}
        if not _valid_driver_snapshot(snapshot):
            raise ValueError("invalid public driver axis or timing")
        return snapshot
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
    snapshot = {"schema_version": 1, "driver": profile["driver"], **_select(profile, (*TIMINGS, "device_kind")),
                "axes": axes}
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
    if (not isinstance(snapshot, dict) or not isinstance(digest, str) or not is_driver_name(backend)
            or snapshot.get("driver") != backend or type(snapshot.get("schema_version")) is not int):
        return False
    try:
        if backend not in ("simulator", "modbus"):
            # Neither a live node nor an archive is authority to load a local entry point.
            return (snapshot["schema_version"] == 2 and _valid_driver_snapshot(snapshot)
                    and profile_digest(snapshot) == digest)
        if snapshot["schema_version"] != 1:
            return False
        parsed = copy.deepcopy(snapshot)
        for section in ("modbus", "mocap"):
            if section in parsed:
                parsed[section]["host"] = "redacted"
        safe = profile_snapshot(validate_builtin_snapshot(parsed), hashed_tracker_ids=True)
        return safe == snapshot and profile_digest(safe) == digest
    except (AttributeError, KeyError, OverflowError, TypeError, ValueError):
        return False
