# Majd
"""Local robot travel profiles taught from a repeatable reference pose."""

import math

from aurora.json_utils import read_json_object, write_snapshot
from aurora.paths import REPOSITORY_ROOT
from aurora.robot.can_protocol import (
    AXES,
    MAX_TRAVEL_DEG,
    MOTOR_AXES,
    SERVO_AXES,
    SERVO_PWM_RANGE,
    from_can_angle,
    to_can_angle,
)
from aurora.robot.servo_angles import PWM_TOLERANCE_US, angle_from_pwm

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


def _read_profiles():
    try:
        return read_json_object(PROFILE_PATH)
    except FileNotFoundError:
        return {}


def _validated_profile(document, key):
    profile = document.get(key, {})
    if not isinstance(profile, dict):
        raise ValueError("Invalid robot limits profile.")
    for axis, bounds in profile.items():
        if not isinstance(bounds, list) or len(bounds) != 2:
            raise ValueError("Invalid robot limits entry.")
        validate_range(axis, *bounds)
    return profile


def load_profile(host, channel):
    return _validated_profile(_read_profiles(), f"{host}/{channel}")


def save_range(host, channel, axis, lower, upper):
    bounds = validate_range(axis, lower, upper)
    document = _read_profiles()
    key = f"{host}/{channel}"
    document[key] = {**_validated_profile(document, key), axis: bounds}
    write_snapshot(PROFILE_PATH, document)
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
    lower = max(taught[0] + PWM_TOLERANCE_US, pulse_min)
    upper = min(taught[1], pulse_max)
    if lower > upper:
        raise ValueError(f"{SERVO_AXES[axis][0]} taught range does not overlap its firmware angle range.")
    return (angle_from_pwm(axis, upper, pulse_min, pulse_max),
            angle_from_pwm(axis, lower, pulse_min, pulse_max))


def check_servo_target(axis, bounds, target):
    if not bounds[0] - 0.0001 <= target <= bounds[1] + 0.0001:
        raise ValueError(f"{SERVO_AXES[axis][0]} target is outside the taught range ({bounds[0]:.2f}° to {bounds[1]:.2f}°).")
