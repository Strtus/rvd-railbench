"""Experiment-side sources for the three rail coordinates used by a node run."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

AXES = ("x", "y", "z")
LEGACY_SPEED_FLOOR = 0.1
DEFAULT_FIXED_TOLERANCE_M = 1e-9
FIXED_SPEED_EPSILON_M_S = 1e-12


class AxisSourceError(ValueError):
    pass


def _finite(value: Any, label: str) -> float:
    if not isinstance(value, bool) and isinstance(value, (float, int)):
        try:
            number = float(value)
        except OverflowError:
            number = math.inf
        if math.isfinite(number):
            return number
    raise AxisSourceError(f"{label} must be a finite number")


def _unique_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result = {}
    for name, value in pairs:
        if name in result:
            raise AxisSourceError(f"duplicate axis-source key: {name}")
        result[name] = value
    return result


@dataclass(frozen=True)
class _Axis:
    source: str
    position: float | None = None
    tolerance: float = DEFAULT_FIXED_TOLERANCE_M
    floor: float | None = None


def _axis(name: str, spec: Any) -> _Axis:
    if not isinstance(spec, dict):
        raise AxisSourceError(f"{name} must be an object with a source")
    source = spec.get("source")
    if source == "physical":
        keys = {"source", "min_speed_m_s"}
        floor = None
        if "min_speed_m_s" in spec:
            floor = _finite(spec["min_speed_m_s"], f"{name}.min_speed_m_s")
            if floor < 0:
                raise AxisSourceError(f"{name}.min_speed_m_s must be nonnegative")
        axis = _Axis(source, floor=floor)
    elif source == "simulated":
        keys = {"source", "initial_m"}
        axis = _Axis(source, _finite(spec.get("initial_m"), f"{name}.initial_m"))
    elif source == "fixed":
        keys = {"source", "position_m", "tolerance_m"}
        tolerance = _finite(spec.get("tolerance_m", DEFAULT_FIXED_TOLERANCE_M), f"{name}.tolerance_m")
        if tolerance < 0:
            raise AxisSourceError(f"{name}.tolerance_m must be nonnegative")
        axis = _Axis(source, _finite(spec.get("position_m"), f"{name}.position_m"), tolerance)
    else:
        raise AxisSourceError(f"{name}.source must be physical, simulated or fixed")
    if unknown := set(spec) - keys:
        raise AxisSourceError(f"unknown {name} {source} settings: {', '.join(sorted(unknown))}")
    return axis


class AxisSources:
    def __init__(self, axes: dict[str, _Axis], path: Path | None) -> None:
        self._axes = axes
        self.path = path
        self.physical = tuple(a for a in AXES if axes[a].source == "physical")
        self.simulated = tuple(a for a in AXES if axes[a].source == "simulated")
        self.fixed = tuple(a for a in AXES if axes[a].source == "fixed")
        if not self.physical:
            raise AxisSourceError("a node run needs at least one physical axis")

    @classmethod
    def legacy(cls, simulated: Iterable[str] = ()) -> AxisSources:
        names = tuple(simulated)
        if set(names) - set(AXES) or len(names) != len(set(names)):
            raise AxisSourceError("legacy simulated axes must be distinct x, y or z")
        return cls({a: _Axis("simulated" if a in names else "physical") for a in AXES}, None)

    @classmethod
    def from_file(cls, path: Path) -> AxisSources:
        path = Path(path).expanduser().resolve()
        try:
            layout = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique_keys)
            if not isinstance(layout, dict) or set(layout) != {"axes"}:
                raise AxisSourceError("axis-source file must contain an axes object")
            specs = layout["axes"]
            if not isinstance(specs, dict) or set(specs) != set(AXES):
                raise AxisSourceError("declare a source for exactly x, y and z")
            return cls({a: _axis(a, specs[a]) for a in AXES}, path)
        except (OSError, ValueError) as error:
            raise AxisSourceError(f"{path}: {error}") from error

    def initial_positions(self, node_position: Mapping[str, float]) -> dict[str, float]:
        """Freeze nonphysical coordinates once. Only the old virtual-Z mode needs an encoder."""
        result = {}
        for name in (*self.simulated, *self.fixed):
            value = self._axes[name].position
            if value is None:
                if name not in node_position:
                    raise AxisSourceError(f"simulated {name} needs an explicit initial_m on a node without {name}")
                value = _finite(node_position[name], f"node position {name}")
            result[name] = value
        return result

    def validate_fixed(self, target: Mapping[str, float], velocity: Mapping[str, float]) -> None:
        """Check the entire fixed subspace before sending any physical command."""
        for name in self.fixed:
            axis = self._axes[name]
            assert axis.position is not None  # fixed axes require position_m
            position = _finite(target.get(name), f"{name} target")
            speed = _finite(velocity.get(name), f"{name} velocity")
            if abs(position - axis.position) > axis.tolerance or abs(speed) > FIXED_SPEED_EPSILON_M_S:
                raise AxisSourceError(f"fixed {name} requires position {axis.position:g} m "
                                      f"(tolerance {axis.tolerance:g} m) and zero velocity")

    def speed_floors(self, caps_axes: Mapping[str, Mapping[str, Any]], *, external: bool = False) -> dict[str, float]:
        floors = {}
        for name in self.physical:
            if name not in caps_axes:
                raise AxisSourceError(f"the node does not expose physical axis {name}")
            capability = caps_axes[name]
            low = _finite(capability.get("min_speed"), f"node {name}.min_speed")
            high = _finite(capability.get("max_speed"), f"node {name}.max_speed")
            if not 0 <= low <= high or high == 0:
                raise AxisSourceError(f"invalid node speed limits for {name}")
            requested = self._axes[name].floor
            if requested is None:
                requested = LEGACY_SPEED_FLOOR * high if self.path is None and not external else low
            if requested > high:
                raise AxisSourceError(f"{name}.min_speed_m_s exceeds the node speed limit {high:g} m/s")
            floors[name] = max(low, requested)
        return floors

    def describe(self) -> dict[str, dict[str, Any]]:
        result = {}
        for name in AXES:
            axis = self._axes[name]
            spec: dict[str, Any] = {"source": axis.source}
            if axis.source == "simulated":
                if axis.position is None:
                    spec["initial_from"] = "node_position"
                else:
                    spec["initial_m"] = axis.position
            elif axis.source == "fixed":
                spec.update(position_m=axis.position, tolerance_m=axis.tolerance)
            elif axis.floor is not None:
                spec["min_speed_m_s"] = axis.floor
            result[name] = spec
        return result


def load_axis_sources(files: Iterable[Path], *, simulated: Iterable[str] = (),
                      explicit: Path | None = None) -> AxisSources:
    """Use an explicit JSON layout, else the single .axes.json adjacent to an active INI."""
    if explicit is None:
        candidates = {Path(path).with_suffix(".axes.json").resolve() for path in files}
        found = sorted(path for path in candidates if path.exists())
        if len(found) > 1:
            raise AxisSourceError("multiple axis-source files found; select one with --axis-sources: "
                                  + ", ".join(str(p) for p in found))
        if not found:
            return AxisSources.legacy(simulated)
        explicit = found[0]
    sources = AxisSources.from_file(explicit)
    selected = tuple(simulated)
    if selected and set(selected) != set(sources.simulated):
        raise AxisSourceError("selected simulated axes conflict with the axis-source file")
    return sources
