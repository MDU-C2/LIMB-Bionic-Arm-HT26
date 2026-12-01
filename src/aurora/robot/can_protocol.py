# Majd, Christian
"""CAN messages and limits shared by the desktop and the Orin bench tool."""

import math
import struct

AXES = {
    "elbow": ("Bicep / Elbow", 0x240, 0x140, 0x4A0),
    "updown": ("Shoulder up/down", 0x220, 0x120, 0x4A2),
    "leftright": ("Shoulder left/right", 0x221, 0x121, 0x4A3),
    "upper": ("Upper arm rotation", 0x222, 0x122, 0x4A1),
}
MAX_ABS_TARGET_DEG = 10.0
MAX_STEP_DEG = 5.0
FEEDBACK_TIMEOUT = 1.5
MOTION_TIMEOUT = 7.0
JOG_STEP_DEG = 1.0
JOG_SPEED_DPS = 1.0
ARRIVAL_TOLERANCE_DEG = 0.1
BENCH_PROTOCOL_VERSION = 2


def payload(target, speed):
    """Encode a limited absolute joint target and velocity in degrees."""
    if not math.isfinite(speed) or not 0 < speed <= 1:
        raise ValueError("Speed must be greater than 0 and at most 1 degree/s.")
    if not math.isfinite(target) or abs(target) > MAX_ABS_TARGET_DEG:
        raise ValueError(f"Target must be within ±{MAX_ABS_TARGET_DEG:g} degrees for a bench test.")
    return struct.pack("<ff", target, speed)


def jog_target(angle, direction):
    """Translate a single button press into a bounded absolute CAN target."""
    if type(direction) is not int or direction not in (-1, 1):
        raise ValueError("Choose a positive or negative jog.")
    if not math.isfinite(angle) or abs(angle) > MAX_ABS_TARGET_DEG:
        raise ValueError("The reported angle is outside the bench range.")
    target = min(MAX_ABS_TARGET_DEG, max(-MAX_ABS_TARGET_DEG, angle + JOG_STEP_DEG * direction))
    if abs(target - angle) <= ARRIVAL_TOLERANCE_DEG:
        raise ValueError("The joint is at the bench limit in that direction.")
    return target


class BenchMotion:
    """Track a submitted target using reported angles, which may be estimates."""

    def __init__(self, start, target, now):
        self.start = start
        self.target = target
        self.started_at = now
        self.near_since = None

    def reached(self, angle, now):
        if abs(angle - self.target) > ARRIVAL_TOLERANCE_DEG:
            self.near_since = None
            return False
        if self.near_since is None:
            self.near_since = now
        return now - self.near_since >= 0.15

    def timeout_reason(self, angle):
        if abs(angle - self.start) <= ARRIVAL_TOLERANCE_DEG:
            return "Movement timeout: the reported angle did not change"
        return "Movement timeout: the reported angle did not reach the target"
