"""Simulated group positioning with synchronized arrival and a shared progress curve."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Callable, Iterable

from .backend import BackendError, Sample
from .profile import axes as profile_axes


@dataclass(frozen=True)
class CoordinatedSegment:
    start: dict[str, float]
    target: dict[str, float]
    started: float
    duration: float

    @classmethod
    def plan(cls, start: dict[str, float], target: dict[str, float], speeds: dict[str, float],
             accelerations: dict[str, float], now: float) -> CoordinatedSegment:
        """Fit every axis to the same cubic ease-in/ease-out profile within its own limits."""
        if not (start.keys() == target.keys() == speeds.keys() == accelerations.keys()):
            raise BackendError("group positions and limits must name the same axes")
        duration = 0.0
        for axis, goal in target.items():
            distance = abs(goal - start[axis])
            speed, acceleration = speeds[axis], accelerations[axis]
            if not all(map(math.isfinite, (distance, speed, acceleration))) or speed < 0 or acceleration <= 0:
                raise BackendError(f"{axis} has invalid motion parameters")
            if distance:
                if not speed:
                    raise BackendError(f"{axis} requires a positive speed to move")
                # For s(u) = 3u² - 2u³ on [0,1], max |s'| = 1.5 and max |s''| = 6.
                duration = max(duration, 1.5 * distance / speed, math.sqrt(6.0 * distance / acceleration))
        if not math.isfinite(duration):
            raise BackendError("group move duration must be finite")
        return cls(dict(start), dict(target), now, duration)

    def position_at(self, now: float) -> dict[str, float]:
        elapsed = now - self.started
        if elapsed >= self.duration:
            return dict(self.target)
        if elapsed <= 0:
            return dict(self.start)
        u = elapsed / self.duration
        progress = u * u * (3.0 - 2.0 * u)
        return {a: v + (self.target[a] - v) * progress for a, v in self.start.items()}


class CoordinatedBackend:
    """An ideal interpolator. Retargeting starts a rest-to-rest segment at the current position.

    One node control thread owns this backend. A partial update retains the previous targets and
    speed caps of other axes. An identical update leaves the current segment running. An explicit
    stop freezes the whole group immediately. This models neither drive inertia nor stopping distance.
    """

    name = "coordinated-simulator"
    connected = True  # Available in-process; feedback provenance is simulated.

    def __init__(self, profile: dict[str, Any], allow_motion: bool = True,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.profile = profile
        self.axes = profile_axes(profile)
        self.allow_motion = allow_motion
        self._clock = clock
        specs = profile["axes"]
        start = {n: float(specs[n].get("start", min(max(0.0, a.minimum), a.maximum)))
                 for n, a in self.axes.items()}
        self._acceleration = {n: float(specs[n].get("acceleration", a.max_speed)) for n, a in self.axes.items()}
        self._speed = dict.fromkeys(self.axes, 0.0)
        self._target = dict(start)
        self._segment = CoordinatedSegment(start, dict(start), clock(), 0.0)
        self.armed: set[str] = set()
        self.status = {
            "feedback_source": "simulated",
            "interpolation": "synchronized-cubic",
            "feedback_quantization": "continuous-ideal",
            "resolution_role": "advertised-axis-increment-not-applied-to-feedback",
            "acceleration_limit_scope": "rest-to-rest-segment",
            "retarget_model": "instantaneous-velocity-reset",
            "stop_model": "instantaneous-position-hold",
        }

    @property
    def active(self) -> bool:
        return bool(self.armed)

    def read(self) -> Sample:
        begin = self._clock()
        return Sample(self._position_at(begin), begin, self._clock() - begin)

    def _position_at(self, now: float) -> dict[str, float]:
        return self._segment.position_at(now)

    def _plan(self, start: dict[str, float], target: dict[str, float], speeds: dict[str, float],
              now: float) -> CoordinatedSegment:
        return CoordinatedSegment.plan(start, target, speeds, self._acceleration, now)

    def _require_motion(self) -> None:
        if not self.allow_motion:
            raise BackendError("node is read-only")

    def arm(self, names: Iterable[str]) -> None:
        self._require_motion()
        names = set(names)
        if not names or any(n not in self.axes or not self.axes[n].motion for n in names):
            raise BackendError("arm requires available motion axes")
        self.armed.update(names)

    def command(self, targets: dict[str, float], speeds: dict[str, float]) -> None:
        self._require_motion()
        if not targets or targets.keys() != speeds.keys():
            raise BackendError("group commands require a target and speed for each selected axis")
        for name, target in targets.items():
            if name not in self.armed:
                raise BackendError(f"{name} not armed")
            axis, speed = self.axes[name], speeds[name]
            if (isinstance(target, bool) or not isinstance(target, (int, float))
                    or not axis.minimum <= target <= axis.maximum):
                raise BackendError(f"{name} target outside travel limits")
            if (isinstance(speed, bool) or not isinstance(speed, (int, float))
                    or not axis.min_speed <= speed <= axis.max_speed):
                raise BackendError(f"{name} speed outside limits")
        goal = {**self._target, **targets}
        limits = {**self._speed, **speeds}
        if goal == self._target and limits == self._speed:
            return
        now = self._clock()
        segment = self._plan(self._position_at(now), goal, limits, now)
        self._segment, self._target, self._speed = segment, goal, limits

    def stop(self, force: bool = False, keep: frozenset[str] | set[str] = frozenset()) -> None:
        now = self._clock()
        here = self._position_at(now)
        # Coupled stages also interpolate motor coordinates; retain their sampled values through the stop.
        channels = self._segment.position_at(now)
        self._segment = CoordinatedSegment(channels, dict(channels), now, 0.0)
        self._target = dict(here)
        self._speed = dict.fromkeys(self.axes, 0.0)
        self.armed.intersection_update(n for n in keep if n in self.axes and self.axes[n].hold)

    def close(self) -> None:
        self.stop()
