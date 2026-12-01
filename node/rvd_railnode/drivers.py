"""Hardware drivers exported by installed packages in the rvd_railnode.drivers entry-point group."""

from __future__ import annotations

import inspect
import re
from dataclasses import dataclass
from functools import lru_cache
from importlib import metadata
from typing import TYPE_CHECKING, Any, Callable, Literal, Protocol, TypeGuard

from .profile import ProfileError, _modbus, _simulator

if TYPE_CHECKING:
    from .backend import Backend

ENTRY_POINT_GROUP = "rvd_railnode.drivers"
_BUILTINS = {"simulator", "modbus", "coordinated-simulator", "corexy-simulator"}
_NAME = re.compile(r"[a-z][a-z0-9_-]{0,63}")


class DriverOpener(Protocol):
    def __call__(self, profile: dict[str, Any], allow_motion: bool, *, clock: Callable[[], float]) -> Backend: ...


@dataclass(frozen=True)
class DriverSpec:
    """An entry point exports one instance. validate and bounds must not access the device.

    bounds returns each axis's lower limit, upper limit and encoder increment in m or rad.
    open receives the motion permission and the node's monotonic clock. command_model describes
    whether one position command starts independent axes or a coordinated group operation.
    evidence is the driver's declaration. A site's device_kind is required to corroborate an
    external driver's physical declaration.
    """

    name: str
    open: DriverOpener
    validate: Callable[[dict[str, Any]], None]
    bounds: Callable[[dict[str, Any]], tuple[float, float, float]]
    evidence: Literal["unknown", "simulated", "physical"] = "unknown"
    command_model: Literal["unspecified", "independent-position", "coordinated-position"] = "unspecified"


def is_driver_name(value: object) -> TypeGuard[str]:
    """Check a driver identifier without loading installed metadata or driver code."""
    return isinstance(value, str) and _NAME.fullmatch(value) is not None


def _sim_bounds(axis: dict[str, Any]) -> tuple[float, float, float]:
    return float(axis["minimum"]), float(axis["maximum"]), float(axis.get("resolution", 1e-6))


def _plc_bounds(axis: dict[str, Any]) -> tuple[float, float, float]:
    scale = float(axis["scale"])
    low, high = sorted(((axis["min_count"] - axis["zero"]) * scale, (axis["max_count"] - axis["zero"]) * scale))
    return low, high, abs(scale)


def _coordinated_profile(profile: dict[str, Any]) -> None:
    _simulator(profile)
    if any(axis.get("hold") for axis in profile["axes"].values()):
        raise ProfileError("coordinated-simulator does not support holding or parking axes")


def _corexy_profile(profile: dict[str, Any]) -> None:
    from .corexy import validate_profile

    _simulator(profile)
    validate_profile(profile)


def _builtin(name: str) -> DriverSpec:
    if name == "modbus":
        from .plc import PlcBackend

        return DriverSpec(name, PlcBackend, _modbus, _plc_bounds, "physical", "independent-position")
    if name == "simulator":
        from .sim import SimBackend

        return DriverSpec(name, SimBackend, _simulator, _sim_bounds, "simulated", "independent-position")
    if name == "coordinated-simulator":
        from .coordinated import CoordinatedBackend

        return DriverSpec(name, CoordinatedBackend, _coordinated_profile, _sim_bounds,
                          evidence="simulated", command_model="coordinated-position")
    if name == "corexy-simulator":
        from .corexy import CoreXYBackend

        return DriverSpec(name, CoreXYBackend, _corexy_profile, _sim_bounds, "simulated", "coordinated-position")
    raise ProfileError(f"unknown built-in driver {name!r}")


def _check_hook(driver: str, name: str, hook: Any, *args: Any, **kwargs: Any) -> None:
    if not callable(hook):
        raise ProfileError(f"driver {driver!r}: {name} must be callable")
    try:
        signature = inspect.signature(hook)
    except (ValueError, TypeError):
        return  # Some extension callables expose no Python signature.
    try:
        signature.bind(*args, **kwargs)
    except TypeError as exc:
        raise ProfileError(f"driver {driver!r}: incompatible {name} signature: {exc}") from exc


@lru_cache(maxsize=None)
def _resolve(name: str) -> DriverSpec:
    try:
        matches = list(metadata.entry_points(group=ENTRY_POINT_GROUP, name=name))
    except Exception as exc:
        raise ProfileError(f"cannot discover installed driver {name!r}: {exc}") from exc
    if len(matches) > 1 or (matches and name in _BUILTINS):
        raise ProfileError(f"conflicting registrations for driver {name!r}")
    if name in _BUILTINS:
        return _builtin(name)
    if not matches:
        raise ProfileError(f"unknown driver {name!r}; install its driver package on the node")
    try:
        spec = matches[0].load()
    except Exception as exc:
        raise ProfileError(f"cannot load installed driver {name!r}: {exc}") from exc
    if not isinstance(spec, DriverSpec) or spec.name != name:
        raise ProfileError(f"driver entry point {name!r} must export a DriverSpec with the same name")
    if spec.evidence not in ("unknown", "simulated", "physical"):
        raise ProfileError(f"installed driver {name!r} evidence must be unknown, simulated or physical")
    if spec.command_model not in ("unspecified", "independent-position", "coordinated-position"):
        raise ProfileError(f"driver {name!r} declares an unsupported command model")
    _check_hook(name, "open", spec.open, {}, False, clock=lambda: 0.0)
    _check_hook(name, "validate", spec.validate, {})
    _check_hook(name, "bounds", spec.bounds, {})
    return spec


def get_driver(name: object) -> DriverSpec:
    """Resolve only registered names. Installed driver objects are reused for the life of the node process."""
    if not is_driver_name(name):
        raise ProfileError("driver must be a registered identifier using lowercase letters, digits, '-' or '_'")
    return _resolve(name)
