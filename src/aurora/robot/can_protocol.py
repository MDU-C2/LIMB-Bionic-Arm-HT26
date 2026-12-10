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
SERVO_AXES = {
    "wrist": ("Wrist", 0x260, 0x160, None),
    "thumb": ("Thumb", 0x261, 0x162, None),
    "index": ("Index finger", 0x262, 0x163, None),
    "middle": ("Middle finger", 0x263, 0x164, None),
    "ring": ("Ring finger", 0x264, 0x165, None),
    "pinky": ("Little finger", 0x265, 0x166, None),
}
# The hand controller uses logical angles and publishes no servo positions.
SERVO_LIMITS = {
    "wrist": (140.0, 100.0),
    "thumb": (30.0, 40.0),
    "index": (85.0, 40.0),
    "middle": (90.0, 40.0),
    "ring": (50.0, 40.0),
    "pinky": (90.0, 120.0),
}
MOTOR_AXES = {**AXES, **SERVO_AXES}
MAX_ABS_TARGET_DEG = 10.0
DEFAULT_JOINT_SPEED_DPS = 1.0
MAX_TRAVEL_DEG = {"elbow": 90.0, "updown": 60.0, "leftright": 60.0, "upper": 60.0}
MAX_JOINT_SPEED_DPS = 10.0
MAX_MOVE_SECONDS = 120.0
FINGER_POSES = {
    "open": {key: 0.0 for key in SERVO_AXES if key != "wrist"},
    "close": {key: 0.0 if key == "thumb" else limit
              for key, (limit, _) in SERVO_LIMITS.items() if key != "wrist"},
}
FEEDBACK_TIMEOUT = 1.5
MOTION_TIMEOUT = 7.0
JOG_STEP_DEG = 1.0
ARRIVAL_TOLERANCE_DEG = 0.1
CAN_PAUSED_PREFIX = "[AURORA-CAN-PAUSED] "
BENCH_PROTOCOL_VERSION = 2
POSE_PROTOCOL_VERSION = 3
ADJUSTABLE_LIMITS_PROTOCOL_VERSION = 4


def servo_payload(axis, target, speed):
    maximum, speed_limit = SERVO_LIMITS[axis]
    if not math.isfinite(target) or not 0 <= target <= maximum:
        raise ValueError(f"{MOTOR_AXES[axis][0]} accepts 0° to {maximum:g}°.")
    if not math.isfinite(speed) or not 0 < speed <= speed_limit:
        raise ValueError(f"Servo speed must be greater than 0 and at most {speed_limit:g}°/s.")
    return struct.pack("<ff", target, speed)


def joint_limits(axis, travel, speed):
    if type(travel) not in (int, float) or not 0 < travel <= 90:
        raise ValueError("Arm travel limit must be greater than 0° and at most 90°.")
    if type(speed) not in (int, float) or not 0 < speed <= MAX_JOINT_SPEED_DPS:
        raise ValueError("Arm speed cap must be greater than 0 and at most 10°/s.")
    return min(travel, MAX_TRAVEL_DEG[axis]), speed


def move_timeout(distance, speed):
    seconds = distance / speed + 3.0
    if not math.isfinite(seconds) or seconds > MAX_MOVE_SECONDS:
        raise ValueError("Choose a faster speed or shorter move. The maximum motion time is 120 seconds.")
    return max(MOTION_TIMEOUT, seconds)


def payload(target, speed, *, travel=MAX_ABS_TARGET_DEG, speed_limit=DEFAULT_JOINT_SPEED_DPS):
    """Encode an absolute joint target and velocity in degrees."""
    if not math.isfinite(speed) or not 0 < speed <= speed_limit:
        raise ValueError(f"Speed must be greater than 0 and at most {speed_limit:g}°/s.")
    if not math.isfinite(target) or abs(target) > travel:
        raise ValueError(f"Target must be within ±{travel:g}° of the ESP32 boot pose.")
    return struct.pack("<ff", target, speed)


def jog_target(angle, direction, travel=MAX_ABS_TARGET_DEG):
    """Translate a jog into a bounded absolute CAN target."""
    if type(direction) is not int or direction not in (-1, 1):
        raise ValueError("Choose a positive or negative jog.")
    if not math.isfinite(angle) or abs(angle) > travel:
        raise ValueError("The reported angle is outside the bench range.")
    target = min(travel, max(-travel, angle + JOG_STEP_DEG * direction))
    if abs(target - angle) <= ARRIVAL_TOLERANCE_DEG:
        raise ValueError("The joint is at the bench limit in that direction.")
    return target


class BenchMotion:
    """Track a submitted target using reported angles, which may be estimates."""

    def __init__(self, start, target, now, timeout=MOTION_TIMEOUT):
        self.start = start
        self.target = target
        self.started_at = now
        self.timeout = timeout
        self.near_since = None

    def reached(self, angle, now):
        if abs(angle - self.target) > ARRIVAL_TOLERANCE_DEG:
            self.near_since = None
            return False
        if self.near_since is None:
            self.near_since = now
        return now - self.near_since >= 0.15

    def timeout_reason(self, angle):
        detail = f"start {self.start:.2f}°, last {angle:.2f}°, target {self.target:.2f}° from boot"
        if abs(angle - self.start) <= ARRIVAL_TOLERANCE_DEG:
            return f"Movement timeout: angle did not change ({detail})"
        return f"Movement timeout: target not reached ({detail})"
