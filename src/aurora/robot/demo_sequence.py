# Christian Mokhtar, Majd
"""Thumbs-up sequence shared by desktop preview and the offline Orin kit."""

import math
import struct
from collections import namedtuple

if __package__:
    from .can_protocol import AXES, SERVO_AXES, check_operator_arm_target, payload, servo_payload
else:  # The offline kit keeps its modules in one directory.
    from can_protocol import AXES, SERVO_AXES, check_operator_arm_target, payload, servo_payload

DEMO_AXES = ("updown", "upper", "elbow")
DEMO_PROTOCOL = 3
STOP_ACK = {"updown": 0x3A0, "upper": 0x3A2, "elbow": 0x3A3}
WRIST_STOP = 0x160
FINGER_STOP = 0x161
FINGERS = {"thumb": 0, "index": 85, "middle": 90, "ring": 50, "pinky": 90}
DEMO_DEFAULTS = {"updown": 10.0, "upper": 3.0, "elbow": 5.0, "wrist": 3.0}
Step = namedtuple("Step", "kind label axis target frames delay")


def build_sequence(targets, finger_limits=None):
    """Keep arm waypoints bounded and board feedback separate from servo timing."""
    wrist = targets["wrist"]
    if not math.isfinite(wrist) or not 0 <= wrist <= 10:
        raise ValueError("Wrist target must be between 0 and 10 degrees.")
    finger_limits = {} if finger_limits is None else finger_limits
    if not isinstance(finger_limits, dict) or finger_limits.keys() - FINGERS.keys():
        raise ValueError("Invalid demo finger ranges.")
    for axis, bounds in finger_limits.items():
        if not isinstance(bounds, (list, tuple)) or len(bounds) != 2 or not all(
            type(value) in (float, int) for value in bounds
        ) or bounds[0] > bounds[1]:
            raise ValueError("Invalid demo finger range.")
        for value in bounds:
            servo_payload(axis, value, 25)

    def finger_frame(axis, target):
        if axis in finger_limits:
            lower, upper = finger_limits[axis]
            target = min(upper, max(lower, target))
        return SERVO_AXES[axis][1], servo_payload(axis, target, 25)

    open_frames = tuple(finger_frame(axis, 0) for axis in FINGERS)
    closed_frames = tuple(finger_frame(axis, target) for axis, target in FINGERS.items())
    yield Step("timed", "Open fingers", None, None, open_frames, 4.2)
    for axis in DEMO_AXES:
        target = targets[axis]
        check_operator_arm_target(axis, target)
        payload(target, 1)
        name = AXES[axis][0]
        previous = 0.0
        goals = (target, 0.0) if axis == "upper" else (target,)
        for goal in goals:
            distance = abs(goal - previous)
            # Leave room for the bench's feedback arrival tolerance.
            count = math.ceil(distance / 4.8)
            for index in range(1, count + 1):
                angle = previous + (goal - previous) * index / count
                yield Step("move", f"{name} to {angle:+.2f}°", axis, angle, (), 0)
            previous = goal
        yield Step("stop", f"Confirm {name} STOP", axis, None, (), 0)
    if wrist:
        for target in (wrist, 0.0):
            frames = ((0x260, struct.pack("<ff", target, 1)),)
            yield Step("timed", f"Wrist to {target:g}° (timed)", None, None, frames, wrist + 0.6)
        yield Step("timed", "Stop wrist", None, None, ((WRIST_STOP, b""),), 0.1)
    yield Step("timed", "Thumbs up", None, None, closed_frames, 4.2)
