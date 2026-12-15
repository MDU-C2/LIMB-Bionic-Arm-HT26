# Majd
"""Local robot travel profiles taught from a repeatable reference pose."""

import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile

from aurora.paths import REPOSITORY_ROOT
from aurora.robot.can_protocol import (
    AXES, MAX_TRAVEL_DEG, MOTOR_AXES, SERVO_AXES, SERVO_LIMITS,
    SERVO_PWM_RANGE, from_can_angle, to_can_angle,
)

PROFILE_PATH = REPOSITORY_ROOT / ".aurora" / "robot-limits.json"


def validate_range(axis, lower, upper):
    if axis not in MOTOR_AXES or not all(
        type(value) in (float, int) and math.isfinite(value) for value in (lower, upper)
    ):
        raise ValueError("Invalid taught range.")
    if lower >= upper:
        raise ValueError("Minimum must be below maximum.")
    if axis in AXES and not (-2 * MAX_TRAVEL_DEG[axis] <= lower <= 0 <= upper <= 2 * MAX_TRAVEL_DEG[axis]):
        raise ValueError("The arm range must include the calibration reference (0°).")
    if axis in SERVO_AXES and not SERVO_PWM_RANGE[0] <= lower < upper <= SERVO_PWM_RANGE[1]:
        raise ValueError("The taught pulse range is outside the controller's PWM range.")
    return lower, upper


def load_profile(host, channel):
    try:
        document = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    if not isinstance(document, dict):
        raise ValueError("Invalid robot limits file.")
    profile = document.get(f"{host}/{channel}", {})
    if not isinstance(profile, dict):
        raise ValueError("Invalid robot limits profile.")
    for axis, bounds in profile.items():
        if not isinstance(bounds, list) or len(bounds) != 2:
            raise ValueError("Invalid robot limits entry.")
        validate_range(axis, *bounds)
    return profile


def save_range(host, channel, axis, lower, upper):
    bounds = validate_range(axis, lower, upper)
    try:
        document = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
    except FileNotFoundError:
        document = {}
    key = f"{host}/{channel}"
    document[key] = {**load_profile(host, channel), axis: bounds}
    PROFILE_PATH.parent.mkdir(parents=True, exist_ok=True)
    file = NamedTemporaryFile(mode="w", encoding="utf-8", dir=PROFILE_PATH.parent, delete=False)
    temporary = Path(file.name)
    try:
        with file:
            json.dump(document, file, indent=2)
        temporary.replace(PROFILE_PATH)
    finally:
        temporary.unlink(missing_ok=True)
    return bounds


def arm_bounds(axis, bounds, reference, travel):
    ends = sorted(to_can_angle(axis, value, zero=reference) for value in bounds)
    return max(ends[0], -travel), min(ends[1], travel)


def check_arm_target(axis, bounds, reference, target):
    value = from_can_angle(axis, target, zero=reference)
    if not bounds[0] - 0.0001 <= value <= bounds[1] + 0.0001:
        raise ValueError(f"{AXES[axis][0]} target is outside the taught range ({bounds[0]:g}° to {bounds[1]:g}°).")


def servo_angle_bounds(axis, taught, pulse_min, pulse_max):
    # Current hand firmware maps all six logical angles from high PWM to low PWM.
    # Leave room for PWM quantization at a taught endpoint inside the firmware range.
    lower = max(taught[0] + 3, pulse_min)
    upper = min(taught[1], pulse_max)
    if lower > upper:
        raise ValueError(f"{SERVO_AXES[axis][0]} taught range does not overlap its firmware angle range.")
    angle_per_us = SERVO_LIMITS[axis][0] / (pulse_max - pulse_min)
    return (pulse_max - upper) * angle_per_us, (pulse_max - lower) * angle_per_us


def check_servo_target(axis, bounds, target):
    if not bounds[0] - 0.0001 <= target <= bounds[1] + 0.0001:
        raise ValueError(f"{SERVO_AXES[axis][0]} target is outside the taught range ({bounds[0]:.2f}° to {bounds[1]:.2f}°).")
