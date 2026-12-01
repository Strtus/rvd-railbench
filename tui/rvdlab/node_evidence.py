"""Interpret node and site declarations identically during acquisition and offline review."""

from typing import Any


SIMULATORS = ("simulator", "coordinated-simulator", "corexy-simulator")


def check_profile(snapshot: Any, digest: Any, backend: Any) -> str:
    if snapshot is None and digest is None:
        return "unavailable"
    try:
        from rvd_railnode.provenance import verified_snapshot
    except ImportError:  # The TUI also works with an older separately installed node client.
        return "invalid"
    return "verified" if verified_snapshot(snapshot, digest, backend) else "invalid"


def node_axis_execution(axis: str, backend: str, driver_id: str | None, claim: str | None, evidence: str | None,
                        profile_status: str, snapshot: dict | None) -> str:
    if profile_status == "invalid":
        return "unknown"
    verified = snapshot if profile_status == "verified" and isinstance(snapshot, dict) else {}
    if verified and (verified.get("driver") != backend or axis not in verified.get("axes", {})):
        return "unknown"
    kind = verified.get("device_kind")
    if driver_id is None:
        # Original protocol reported only the built-in backend name.
        if backend == "simulator":
            return "simulated"
        if backend == "modbus" and kind is None:
            return "physical"
        return "unknown"
    if driver_id != backend:
        return "unknown"
    if driver_id in SIMULATORS:
        return "simulated" if evidence == "simulated" and kind != "physical" else "unknown"
    if evidence == "simulated" and (kind == "simulated" or (claim == "simulated" and kind is None)):
        return "simulated"
    if kind is None and backend == "modbus" and evidence == "physical" and claim in (None, "physical"):
        return "physical"  # Compatibility with installations preceding site declarations.
    if kind == claim == evidence == "physical":
        return "physical"
    return "unknown"
