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
# These are calibrated angle ranges; the hand reports PWM, not measured position.
SERVO_LIMITS = {
    "wrist": (140.0, 100.0),
    "thumb": (30.0, 40.0),
    "index": (85.0, 40.0),
    "middle": (90.0, 40.0),
    "ring": (50.0, 40.0),
    "pinky": (90.0, 120.0),
}
MOTOR_AXES = {**AXES, **SERVO_AXES}
INVERTED_AXES = frozenset({"elbow", "leftright", "upper"})
MAX_ABS_TARGET_DEG = 10.0
DEFAULT_JOINT_SPEED_DPS = 1.0
MAX_TRAVEL_DEG = {"elbow": 90.0, "updown": 60.0, "leftright": 60.0, "upper": 60.0}
ONE_SIDED_ARM_AXES = frozenset({"elbow", "leftright"})
MAX_JOINT_SPEED_DPS = 10.0
MAX_MOVE_SECONDS = 120.0
FINGER_POSES = {
    "open": {key: 0.0 for key in SERVO_AXES if key != "wrist"},
    "close": {key: limit for key, (limit, _) in SERVO_LIMITS.items() if key != "wrist"},
}
FEEDBACK_TIMEOUT = 1.5
MOTION_TIMEOUT = 7.0
JOG_STEP_DEG = 1.0
ARRIVAL_TOLERANCE_DEG = 0.1
CAN_PAUSED_PREFIX = "[AURORA-CAN-PAUSED] "
CAN_FEEDBACK_WARNING_EXIT = 2
BENCH_PROTOCOL_VERSION = 2
POSE_PROTOCOL_VERSION = 3
ADJUSTABLE_LIMITS_PROTOCOL_VERSION = 4
SERVO_JOG_PROTOCOL_VERSION = 5
SERVO_JOG_ID = 0x270
SERVO_PWM_ID = 0x4A4
ELBOW_STATE_ID = 0x4A5
STEP_COUNT_IDS = {"updown": 0x4A6, "leftright": 0x4A7, "upper": 0x4A8, "elbow": 0x4A9}
ELBOW_STATES = {0: "Ready", 1: "STOP latched", 2: "Step estimate lost", 3: "Stopped"}
ELBOW_BLOCKED_STATES = {ELBOW_STATES[1], ELBOW_STATES[2]}
SERVO_PWM_RANGE = (500, 2500)


def axis_sign(axis):
    return -1 if axis in INVERTED_AXES else 1


def to_can_angle(axis, angle, *, zero=0.0):
    """Encode an operator-frame waypoint relative to its raw CAN zero."""
    return zero + axis_sign(axis) * angle


def from_can_angle(axis, angle, *, zero=0.0):
    """Read a raw CAN angle in the operator's frame."""
    return axis_sign(axis) * (angle - zero)


def check_operator_arm_target(axis, angle):
    if axis in ONE_SIDED_ARM_AXES and not -0.0001 <= angle <= 90.0001:
        raise ValueError(f"{AXES[axis][0]} target must be 0° to 90° from your zero.")


def servo_jog_payload(axis, direction, expanded):
    if axis not in SERVO_AXES or type(direction) is not int or direction not in (-1, 1):
        raise ValueError("Choose a servo and a PWM direction.")
    if type(expanded) is not bool:
        raise ValueError("Choose whether the calibration range is enabled.")
    return bytes((SERVO_AXES[axis][1] - 0x260, int(direction > 0), int(expanded)))


def servo_payload(axis, target, speed):
    maximum, speed_limit = SERVO_LIMITS[axis]
    if not math.isfinite(target) or not 0 <= target <= maximum:
        raise ValueError(f"{MOTOR_AXES[axis][0]} accepts 0° to {maximum:g}°.")
    if not math.isfinite(speed) or not 0 < speed <= speed_limit:
        raise ValueError(f"Servo speed must be greater than 0 and at most {speed_limit:g}°/s.")
    return struct.pack("<ff", target, speed)


def joint_limits(axis, travel, speed):
    if type(travel) not in (int, float) or not math.isfinite(travel) or travel <= 0:
        raise ValueError("Arm travel limit must be a positive number.")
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


def jog_target(angle, direction, travel=MAX_ABS_TARGET_DEG, *, step=JOG_STEP_DEG,
               tolerance=ARRIVAL_TOLERANCE_DEG):
    """Translate a jog into a bounded absolute CAN target."""
    if type(direction) is not int or direction not in (-1, 1):
        raise ValueError("Choose a positive or negative jog.")
    if not math.isfinite(angle) or abs(angle) > travel:
        raise ValueError("The reported angle is outside the bench range.")
    target = min(travel, max(-travel, angle + step * direction))
    if abs(target - angle) <= tolerance:
        raise ValueError("The joint is at the bench limit in that direction.")
    return target


class BenchMotion:
    """Track a submitted target using reported angles, which may be estimates."""

    def __init__(self, start, target, now, timeout=MOTION_TIMEOUT, *, target_steps=None):
        self.start = start
        self.target = target
        self.target_steps = target_steps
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
