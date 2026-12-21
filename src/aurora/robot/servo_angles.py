# Majd
"""Hand firmware maps a larger PWM pulse to a smaller output angle."""

from aurora.robot.can_protocol import SERVO_LIMITS

# LEDC quantization margin, in microseconds.
PWM_TOLERANCE_US = 3
PWM_JOG_US = 10


def angle_from_pwm(axis, pulse, lower, upper):
    """Return logical degrees. Only the motor display clips expanded calibration pulses."""
    if upper <= lower:
        raise ValueError("Invalid servo PWM range.")
    return (upper - pulse) * SERVO_LIMITS[axis][0] / (upper - lower)


def pwm_from_angle(axis, angle, lower, upper):
    """Return the unrounded pulse so each caller can apply its own endpoint policy."""
    if upper <= lower:
        raise ValueError("Invalid servo PWM range.")
    return upper - angle * (upper - lower) / SERVO_LIMITS[axis][0]
