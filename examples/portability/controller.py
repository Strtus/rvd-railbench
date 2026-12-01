"""Editable approach controller. All inputs and outputs use Hill coordinates in metres and m/s."""

import math


VERSION = "1.0"


class ApproachController:
    def __init__(self, axes, parameters):
        self.axes = axes
        self.ramp_steps = parameters["ramp_steps"]
        self.speed = parameters["speed_m_s"]
        self.start = None

    def __call__(self, observation):
        measured = observation.position_m
        if self.start is None:
            self.start = measured
        remaining = max(0, self.ramp_steps - observation.step - 1) / self.ramp_steps
        target = tuple(self.start[i] * remaining if axis in self.axes else measured[i]
                       for i, axis in enumerate("xyz"))
        velocity = tuple(math.copysign(self.speed, r - m) if abs(r - m) > 1e-10 else 0.0
                         for r, m in zip(target, measured))
        return target, velocity
