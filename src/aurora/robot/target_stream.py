# Majd
"""Bounded moving targets for held jogs and the camera twin."""

import math

from aurora.robot.can_protocol import (
    AXES,
    ONE_SIDED_ARM_AXES,
    payload,
    to_can_angle,
)
from aurora.robot.taught_limits import arm_bounds


class TargetStream:
    """One outstanding update per joint. Never replay a backlog of input."""

    def __init__(self):
        self.supported = False
        self.pending = {}
        self.started = {}
        self.last = {}
        self.direction = {}

    def forget(self, key):
        self.pending.pop(key, None)
        self.started.pop(key, None)
        self.last.pop(key, None)
        self.direction.pop(key, None)

    def update(self, remote, key, now, reading, goal, speed, limits, taught, reference, zero=0.):
        if not self.supported:
            raise ValueError("Reconnect with the current AURORA helper for continuous control.")
        if key not in AXES or taught is None:
            raise ValueError("Teach limits before using continuous control.")
        current, stamp = reading
        if not 0 <= now - stamp < .35 or not all(map(math.isfinite, (current, goal, speed))):
            raise ValueError("Continuous control needs fresh CAN readings and finite targets.")
        low, high = arm_bounds(key, taught, reference, limits["travel"])
        if key in ONE_SIDED_ARM_AXES:
            ends = sorted(to_can_angle(key, v, zero=zero) for v in (0, 90))
            low, high = max(low, ends[0]), min(high, ends[1])
        if not low - .01 <= current <= high + .01 or not low <= goal <= high:
            raise ValueError("Outside taught or configured travel.")
        payload(goal, speed, **limits)
        if speed < .5:
            raise ValueError("Use precision mode below 0.5°/s.")
        if key in self.pending:
            if now - self.pending[key] >= .30:
                raise ValueError("Orin did not acknowledge continuous control.")
            return
        if now - self.last.get(key, -math.inf) < .09:
            return
        direction = (goal > current) - (goal < current)
        if self.direction.get(key, 0) * direction < 0:
            # Request a hold before reversing. The firmware ramps joint speed.
            # Only a new, acknowledged update may move in the other direction.
            goal = current
            self.started[key] = now
        self.direction[key] = direction
        elapsed = now - self.started.setdefault(key, now)
        rate = min(speed, 1. + 5. * elapsed)
        lead = min(3., rate * .34)
        target = min(current + lead, max(current - lead, goal))
        remote.send("stream", axis=key, target=target, speed=rate, **limits)
        self.pending[key] = self.last[key] = now
