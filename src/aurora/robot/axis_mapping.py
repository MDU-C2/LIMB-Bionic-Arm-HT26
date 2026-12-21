# Majd
"""Calibration shared by the camera twin and the offline cup checks."""

from math import isfinite

from aurora.json_utils import read_json_object
from aurora.robot.can_protocol import AXES, FEEDBACK_TIMEOUT, SERVO_PWM_RANGE, from_can_angle
from aurora.robot.servo_angles import angle_from_pwm
from aurora.simulation.interactive.settings import LEFT_ARM_LIMITS_DEG

ARM_AXES = ("shoulder_z", "shoulder_y", "shoulder_x", "elbow_x", "wrist_rotation")
SIM_TO_MOTOR = dict(zip(ARM_AXES, ("leftright", "updown", "upper", "elbow", "wrist"), strict=True))
MOTOR_TO_SIM = {motor: axis for axis, motor in SIM_TO_MOTOR.items()}


def load_mapping(path):
    return validate_mapping(read_json_object(path))


def validate_mapping(mapping):
    if not isinstance(mapping, dict) or set(mapping) != set(MOTOR_TO_SIM):
        raise ValueError("Axis map needs leftright, updown, upper, elbow and wrist.")
    for motor, settings in mapping.items():
        limit = LEFT_ARM_LIMITS_DEG[MOTOR_TO_SIM[motor]]
        if (not isinstance(settings, dict) or set(settings) != {"sim_zero", "sim_per_robot"}
                or not all(type(value) in (float, int) and isfinite(value) for value in settings.values())
                or not limit.lower <= settings["sim_zero"] <= limit.upper
                or not 0.1 <= abs(settings["sim_per_robot"]) <= 4):
            raise ValueError(f"{motor}: provide a valid simulator zero and signed degrees-per-degree scale.")
    return mapping


def motor_target(mapping, motor, angle):
    row = mapping[motor]
    return (angle - row["sim_zero"]) / row["sim_per_robot"]


def simulator_target(mapping, motor, target):
    axis = MOTOR_TO_SIM[motor]
    row = mapping[motor]
    value = row["sim_zero"] + target * row["sim_per_robot"]
    limit = LEFT_ARM_LIMITS_DEG[axis]
    if not limit.lower <= value <= limit.upper:
        raise ValueError(f"{motor}: mapped simulator angle {value:.1f}° is outside "
                         f"{limit.lower:g}° to {limit.upper:g}°.")
    return value


def validate_waypoint_mapping(mapping, waypoints):
    for stage, targets in waypoints.items():
        for motor in targets.keys() & MOTOR_TO_SIM.keys():
            try:
                simulator_target(mapping, motor, targets[motor])
            except ValueError as error:
                raise ValueError(f"{stage}: {error}") from error


def feedback_estimates(readings, mapping, now):
    """Project fresh step reports and commanded PWM into simulator degrees.

    No entry here is a measured camera angle or an input to motion control.
    """
    estimates = {}
    for key, (event, stamp) in readings.items():
        if key not in MOTOR_TO_SIM or not 0 <= now - stamp < FEEDBACK_TIMEOUT:
            continue
        if key in AXES:
            angle = event.get("angle")
            if type(angle) not in (int, float) or not isfinite(angle):
                continue
            value = from_can_angle(key, angle)
        else:
            lo, pulse, hi = (event.get(field) for field in ("lower", "pulse", "upper"))
            if not all(type(x) in (int, float) and isfinite(x) for x in (lo, pulse, hi)):
                continue
            if not (SERVO_PWM_RANGE[0] <= lo < hi <= SERVO_PWM_RANGE[1] and lo <= pulse <= hi):
                continue
            value = angle_from_pwm(key, pulse, lo, hi)
        row = mapping[key]
        estimates[MOTOR_TO_SIM[key]] = row["sim_zero"] + value * row["sim_per_robot"]
    return estimates
