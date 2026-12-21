# Majd
"""Exercise the existing nine-stage mug sequencer against in-memory feedback."""

from aurora.robot.can_protocol import (
    AXES,
    MOTOR_AXES,
    SERVO_JOG_PROTOCOL_VERSION,
    payload,
    servo_payload,
)
from aurora.robot.mug_transfer import STAGES, MugTransfer
from aurora.robot.servo_angles import pwm_from_angle


class MemoryBench:
    """Capture desktop requests and encoded target frames. No transport or CAN device."""

    def __init__(self, pulses):
        self.pulses = pulses
        self.requests = []
        self.frames = []
        self.events = [{"event": "ready", "version": SERVO_JOG_PROTOCOL_VERSION}]
        self.process = self  # MugTransfer checks process.poll() before each drain.
        self.events.extend(dict(event="angle", axis=key, angle=0.) for key in AXES)
        for key in pulses:
            self.servo_event(key, 0.)

    def servo_event(self, key, target):
        lo, hi = self.pulses[key]
        pulse = round(pwm_from_angle(key, target, lo, hi))
        self.events.append(dict(event="servo_pwm", axis=key, lower=lo, upper=hi, pulse=pulse))

    def poll(self):
        return None

    def drain(self, *, child_exited):
        events, self.events = self.events, []
        return events

    def heartbeat(self):
        pass

    def send(self, operation, **fields):
        self.requests.append({"op": operation, **fields})
        if operation in ("enable_motion", "disable_motion"):
            state = "enabled" if operation == "enable_motion" else "disabled"
            self.events.append(dict(event="motion_session", state=state))
            return
        if operation != "pose":
            raise ValueError(f"Unexpected operation {operation}")
        stage = STAGES[len(self.frames)]
        encoded = []
        for item in fields["targets"]:
            axis, target, speed = item["axis"], item["target"], item["speed"]
            if axis in AXES:
                body = payload(target, speed, travel=item["travel"])
                self.events.extend((
                    dict(event="angle", axis=axis, angle=target),
                    dict(event="reached", axis=axis, target=target),
                ))
            else:
                body = servo_payload(axis, target, speed)
                self.servo_event(axis, target)
                self.events.append(dict(event="stopped", axis=axis, reason="Timed servo STOP submitted"))
            encoded.append(dict(axis=axis, can_id=hex(MOTOR_AXES[axis][1]), data_hex=body.hex()))
        self.frames.append(dict(stage=stage, targets=encoded))


def rehearse(waypoints, taught, pulses):
    """Use normal enable, reference, waypoint, timeout and completion checks."""
    remote = MemoryBench(pulses)
    messages = []
    motion = MugTransfer(remote, waypoints, taught, messages.append)
    error = None
    try:
        motion.tick()
        motion.validate_limits(check_live_servos=True)
        motion.enable()
        motion.tick()
        motion.start()
        for _ in range(len(STAGES) + 1):
            motion.tick()
        if motion.state != "disabled" or len(remote.frames) != len(STAGES) or motion.pending:
            raise ValueError("Incomplete virtual transfer.")
    except ValueError as exc:
        error = str(exc)
    return dict(offline=True, feedback="synthetic, instantaneous", error=error,
                requests=remote.requests, target_frames=remote.frames, messages=messages)
