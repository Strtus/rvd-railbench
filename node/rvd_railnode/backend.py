"""Backends share one small interface; only the node's control thread calls them."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable, Protocol, runtime_checkable

from .profile import Axis, ProfileError, axes, validate


class BackendError(RuntimeError):
    pass


class InterlockError(BackendError):
    """The device reports a state in which no motion may continue (wrong program, emergency flag)."""


@dataclass
class Sample:
    positions: dict[str, float]
    time: float  # node clock when the read started
    duration: float
    raw: dict[str, int] = field(default_factory=dict)
    dropped: frozenset[str] = frozenset()  # armed servo axes whose drive no longer reports enabled


@runtime_checkable
class Backend(Protocol):
    """A node owns this session. Construction and close must never start motion."""

    name: str
    axes: dict[str, Axis]
    allow_motion: bool
    active: bool
    armed: set[str]
    status: dict[str, Any]

    @property
    def connected(self) -> bool: ...
    def read(self) -> Sample: ...
    def arm(self, names: Iterable[str]) -> None: ...
    def command(self, targets: dict[str, float], speeds: dict[str, float]) -> None: ...
    def stop(self, *, force: bool = False, keep: frozenset[str] | set[str] = frozenset()) -> None: ...
    def close(self) -> None: ...


@runtime_checkable
class HoldingBackend(Protocol):
    """A driver declaring held axes also supports taking them over after a node restart."""

    def adopt(self, names: Iterable[str]) -> list[str]: ...


def read_sample(backend: Backend, clock: Callable[[], float] = time.monotonic) -> Sample:
    """Accept one complete acquisition on the node clock before publishing any of its axes."""
    start = clock()
    sample = backend.read()
    end = clock()
    if not isinstance(sample, Sample) or not isinstance(sample.positions, dict) or sample.positions.keys() != backend.axes.keys():
        raise BackendError("feedback must contain exactly the configured axes")
    for name, value in sample.positions.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise BackendError(f"invalid {name} feedback position")
    for label, value in (("time", sample.time), ("duration", sample.duration)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise BackendError(f"invalid feedback {label}")
    if not start <= sample.time <= end or not 0 <= sample.duration <= end - sample.time:
        raise BackendError("feedback time or duration falls outside the current read")
    if not isinstance(sample.dropped, (set, frozenset)) or not sample.dropped.issubset(backend.axes):
        raise BackendError("feedback drive dropouts must belong to configured axes")
    return sample


def create(profile: dict[str, Any], allow_motion: bool, clock: Callable[[], float] = time.monotonic) -> Backend:
    from .drivers import get_driver

    checked = validate(profile)
    driver = get_driver(checked["driver"])
    expected_axes = axes(checked)
    backend = driver.open(checked, allow_motion, clock=clock)
    try:
        if not isinstance(backend, Backend):
            raise ProfileError(f"{driver.name} did not return a rail-node Backend")
        if backend.name != driver.name or backend.allow_motion is not allow_motion or backend.axes != expected_axes:
            raise ProfileError(f"{driver.name} backend identity, motion permission or axes differ from its profile")
        if any(axis.hold for axis in expected_axes.values()) and not isinstance(backend, HoldingBackend):
            raise ProfileError(f"{driver.name} must implement adopt() for held axes")
        return backend
    except Exception:
        close = getattr(backend, "close", None)
        if callable(close):
            close()
        raise
