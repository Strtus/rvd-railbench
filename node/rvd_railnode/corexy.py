"""Ideal CoreXY simulator. A and B are signed belt travel in metres."""

from __future__ import annotations

import math
from typing import Any, Iterable

from .backend import BackendError
from .coordinated import CoordinatedBackend, CoordinatedSegment
from .profile import ProfileError, _finite, _object, _positive


def _belts(x: float, y: float) -> dict[str, float]:
    return {"a": x + y, "b": x - y}


def _bounded_belts(motors: dict, x: float, y: float, error: type[Exception]) -> dict[str, float]:
    positions = _belts(x, y)
    for name, position in positions.items():
        lower, upper = motors[name]["minimum"], motors[name]["maximum"]
        # Account for the final addition/subtraction (e.g. 0.1 + 0.2 vs 0.3).
        # Snap a one-ULP overshoot to the boundary so the motors stay inside travel.
        inside_roundoff = math.nextafter(lower, -math.inf) <= position <= math.nextafter(upper, math.inf)
        if not math.isfinite(position) or not inside_roundoff:
            raise error(f"CoreXY motor {name.upper()} target {position:g} m outside "
                        f"[{lower:g}, {upper:g}] m")
        positions[name] = max(lower, min(upper, position))
    return positions


def validate_profile(profile: dict[str, Any]) -> None:
    """Validate the coupled workspace after common simulator axis validation."""
    specs = profile["axes"]
    if set(specs) != {"x", "y"}:
        raise ProfileError("CoreXY requires exactly the x and y axes")
    motors = _object(profile.get("motors"), "motors")
    if set(motors) != {"a", "b"}:
        raise ProfileError("CoreXY requires both motors a and b")
    for name, spec in motors.items():
        path = f"motors.{name}"
        _object(spec, path)
        minimum = _finite(spec.get("minimum"), f"{path}.minimum")
        maximum = _finite(spec.get("maximum"), f"{path}.maximum")
        if minimum >= maximum:
            raise ProfileError(f"{path}.minimum must be below maximum")
        for key in ("max_speed", "acceleration"):
            _positive(spec.get(key), f"{path}.{key}")
    start = {n: spec.get("start", min(max(0.0, spec["minimum"]), spec["maximum"])) for n, spec in specs.items()}
    _bounded_belts(motors, **start, error=ProfileError)
    if all("park" in spec for spec in specs.values()):
        _bounded_belts(motors, specs["x"]["park"], specs["y"]["park"], ProfileError)


class CoreXYBackend(CoordinatedBackend):
    """Coordinate a Cartesian move subject to both Cartesian and motor limits."""

    name = "corexy-simulator"

    def adopt(self, names: Iterable[str]) -> list[str]:
        # A fresh in-memory model has no energized state inherited from an earlier process.
        return sorted(n for n in self.armed.intersection(names) if self.axes[n].hold)

    def _plan(self, start: dict[str, float], target: dict[str, float], speeds: dict[str, float],
              now: float) -> CoordinatedSegment:
        # An uncommanded axis holds its reconstructed position, including transform roundoff.
        goal = {n: value if speeds[n] else start[n] for n, value in target.items()}
        motors = self.profile["motors"]
        belts = _bounded_belts(motors, **goal, error=BackendError)
        # One cubic progress curve keeps the entire straight segment inside the
        # convex belt-travel envelope and satisfies the bounds in both frames.
        return CoordinatedSegment.plan(
            {**start, **self._motor_positions(now)}, {**goal, **belts},
            {**speeds, **{n: spec["max_speed"] for n, spec in motors.items()}},
            {**self._acceleration, **{n: spec["acceleration"] for n, spec in motors.items()}}, now)

    def _motor_positions(self, now: float) -> dict[str, float]:
        channels = self._segment.position_at(now)
        if "a" in channels:
            return {"a": channels["a"], "b": channels["b"]}
        return _bounded_belts(self.profile["motors"], **channels, error=BackendError)

    def _position_at(self, now: float) -> dict[str, float]:
        belts = self._motor_positions(now)
        self.status["motor_positions_m"] = belts
        half_a, half_b = belts["a"] / 2, belts["b"] / 2
        return {"x": half_a + half_b, "y": half_a - half_b}
