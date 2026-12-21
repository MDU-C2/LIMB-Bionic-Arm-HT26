# Majd
"""Calibrated fixed-waypoint playback for the camera mug demo."""

import json
from math import isfinite
from time import monotonic

from aurora.robot.can_protocol import (
    AXES,
    FEEDBACK_TIMEOUT,
    MAX_TRAVEL_DEG,
    MOTOR_AXES,
    SERVO_AXES,
    SERVO_JOG_PROTOCOL_VERSION,
    SERVO_LIMITS,
    check_operator_arm_target,
    from_can_angle,
    move_timeout,
    payload,
    servo_payload,
    to_can_angle,
)
from aurora.robot.servo_angles import PWM_TOLERANCE_US, angle_from_pwm, pwm_from_angle
from aurora.robot.taught_limits import check_arm_target, check_servo_target, servo_angle_bounds

STAGES = ("open", "approach", "lower", "grasp", "lift", "transfer", "place", "release", "retreat")
FINGERS = SERVO_LIMITS.keys() - {"wrist"}
GRIP_STAGES = {"open", "grasp", "release"}


def load_plan(path):
    plan = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(plan, dict):
        raise ValueError("The mug plan must contain a pickup center and waypoints.")
    center, radius, waypoints = (plan.get(key) for key in ("pickup_center", "pickup_radius", "waypoints"))
    if (not isinstance(center, list) or len(center) != 2 or
            not all(type(value) in (int, float) and 0 <= value <= 1 for value in center)):
        raise ValueError("Pick a camera center using normalized x and y values from 0 to 1.")
    if type(radius) not in (int, float) or not 0.01 <= radius <= 0.15:
        raise ValueError("Choose a pickup radius from 0.01 to 0.15 of the shorter image side.")
    if not isinstance(waypoints, dict) or set(waypoints) != set(STAGES):
        raise ValueError("Enter each waypoint: " + ", ".join(STAGES))
    for stage in STAGES:
        targets = waypoints[stage]
        if (not isinstance(targets, dict) or not targets or
                not targets.keys() <= MOTOR_AXES.keys() or
                not all(type(value) in (int, float) and isfinite(value) for value in targets.values())):
            raise ValueError(f"{stage}: enter valid motor names and finite angle targets.")
        if stage in GRIP_STAGES and not targets.keys() <= FINGERS:
            raise ValueError(f"{stage}: enter finger targets only.")
        if stage not in GRIP_STAGES and (targets.keys() & FINGERS or not targets.keys() & AXES.keys()):
            raise ValueError(f"{stage}: enter arm targets and optional wrist targets.")
    if (waypoints["open"] != waypoints["release"] or
            waypoints["grasp"].keys() != waypoints["open"].keys() or
            any(waypoints["grasp"][axis] <= target for axis, target in waypoints["open"].items())):
        raise ValueError("Open and release must match. Grasp must close the same fingers.")
    return tuple(center), radius, waypoints


def plan_axes(waypoints):
    return {axis for targets in waypoints.values() for axis in targets}


class MugTransfer:
    """Advance only when Orin reports completion of the current waypoint."""

    @classmethod
    def connect(cls, stack, host, channel, password, waypoints, report):
        """Open the same live mug session for camera pickup and twin playback."""
        from aurora.robot.mug_home import load_home
        from aurora.robot.orin_connection import RemoteBench

        home = load_home(host, channel)
        remote = RemoteBench(host, channel, sorted(plan_axes(waypoints)), password=password)
        stack.callback(remote.shutdown)
        return cls(remote, waypoints, remote.taught, report, home=home)

    def __init__(self, remote, waypoints, taught, report, *, home=None):
        self.remote, self.waypoints, self.taught, self.report = remote, waypoints, taught, report
        self.home = home
        self.home_used = False
        self.reference_name = "manual home" if home else "firmware boot"
        self.zeros = home.zeros if home else dict.fromkeys(AXES, 0.0)
        self.travel = home.travel if home else MAX_TRAVEL_DEG
        self.speeds = {k: min(1., home.caps[k]) if home else 1. for k in AXES}
        self.axes = plan_axes(waypoints)
        self.readings = {}
        from aurora.robot.target_stream import TargetStream

        self.stream = TargetStream()
        self.connected = False
        self.state = "disabled"
        self.stages = None
        self.pending = {}
        self.commanded = {}
        self.feedback_axes = set()
        self.servo_confirmed = set()
        self.deadline = 0.0
        self.enable_deadline = None

    def enable(self, *, check_plan=True, reference_confirmed=False):
        if not self.connected or self.state != "disabled":
            raise ValueError("Wait for Orin, then enable motion.")
        if self.home_used:
            raise ValueError("Close playback and repeat manual homing before the next run.")
        if check_plan or self.home:
            self.validate_limits(check_live_servos=False)
            self.check_reference(monotonic())
        fields = {}
        if self.home:
            if not reference_confirmed:
                raise ValueError("Confirm the physical home marks before enabling mug playback.")
            fields["mug_home"] = self.home.proof
            self.remote.memory.set_calibration(self.zeros, {}, self.zeros, self.taught, self.home.caps)
        self.remote.send("enable_motion", reference_confirmed=reference_confirmed, **fields)
        self.home_used = self.home is not None
        self.state = "enabling"
        self.enable_deadline = monotonic() + 5.0

    def arm_target(self, axis, target):
        check_operator_arm_target(axis, target)
        zero = self.zeros[axis]
        raw = to_can_angle(axis, target, zero=zero)
        payload(raw, self.speeds[axis], travel=self.travel[axis])
        check_arm_target(axis, self.taught[axis], zero, raw)
        return raw

    def validate_limits(self, *, check_live_servos):
        now = monotonic()
        missing = self.axes - self.taught.keys()
        if missing:
            raise ValueError("Teach limits first for " + ", ".join(sorted(missing)) + ".")
        previous_targets = self.zeros.copy()
        for stage in STAGES:
            for axis, target in self.waypoints[stage].items():
                if axis in AXES:
                    raw = self.arm_target(axis, target)
                    move_timeout(abs(raw - previous_targets[axis]), self.speeds[axis])
                    previous_targets[axis] = raw
                else:
                    servo_payload(axis, target, 15.0)
                    if check_live_servos:
                        reading, stamp = self.readings.get(axis, ({}, -float("inf")))
                        if now - stamp >= FEEDBACK_TIMEOUT:
                            raise ValueError(f"Waiting for {MOTOR_AXES[axis][0]} PWM limits.")
                        bounds = servo_angle_bounds(axis, self.taught[axis], reading["lower"], reading["upper"])
                        check_servo_target(axis, bounds, target)

    def check_reference(self, now):
        if self.home:
            self.home.check_counts(self.remote.memory, now)
        for axis in self.axes & AXES.keys():
            reading, stamp = self.readings.get(axis, ({}, -float("inf")))
            if not 0 <= now - stamp < FEEDBACK_TIMEOUT or not abs(reading["angle"]) <= 0.1:
                raise ValueError(f"{AXES[axis][0]} needs fresh feedback at the {self.reference_name} reference.")

    def start(self):
        if self.state != "enabled" or self.stages is not None:
            raise ValueError("Enable motion before starting the pickup.")
        try:
            self.check_reference(monotonic())
        except ValueError:
            if self.home:
                self.stop("Manual home changed. Check the marks and repeat homing.")
            raise
        self.validate_limits(check_live_servos=True)
        self.feedback_axes = self.axes
        self.stages = ((stage, self.waypoints[stage]) for stage in STAGES)
        self.advance(monotonic())

    def start_single(self, axis, target):
        """Send one taught, bounded move from the simulator without using camera data for actuation."""
        if self.state != "enabled" or self.stages is not None:
            raise ValueError("Enable idle motion before sending a joint target.")
        if axis not in self.axes or axis not in self.taught:
            raise ValueError("Teach this joint's travel limits first.")
        now = monotonic()
        reading, stamp = self.readings.get(axis, ({}, -float("inf")))
        if now - stamp >= FEEDBACK_TIMEOUT:
            raise ValueError("Wait for fresh CAN feedback for this joint.")
        if axis in AXES:
            self.arm_target(axis, target)
            current = from_can_angle(axis, reading["angle"])
        elif axis in SERVO_AXES:
            servo_payload(axis, target, 15.0)
            lower, upper = reading["lower"], reading["upper"]
            if upper <= lower:
                raise ValueError("Invalid servo PWM range.")
            bounds = servo_angle_bounds(axis, self.taught[axis], lower, upper)
            check_servo_target(axis, bounds, target)
            current = angle_from_pwm(axis, reading["pulse"], lower, upper)
        if abs(target - current) > 5.0:
            raise ValueError("Choose a target within 5° of the current CAN estimate.")
        self.feedback_axes = {axis}
        self.stages = iter(((MOTOR_AXES[axis][0], {axis: target}),))
        self.advance(now)

    def advance(self, now):
        waypoint = next(self.stages, None)
        if waypoint is None:
            self.stop("Motion commands complete. Verify the result at the arm.")
            return
        commands = []
        timeout = 0.0
        stage, targets = waypoint
        for axis, target in targets.items():
            reading, stamp = self.readings.get(axis, ({}, -float("inf")))
            if now - stamp >= FEEDBACK_TIMEOUT:
                raise ValueError(f"Feedback expired for {MOTOR_AXES[axis][0]}.")
            if axis in AXES:
                raw = self.arm_target(axis, target)
                current = self.zeros[axis] + reading["angle"]
                speed = self.speeds[axis]
                timeout = max(timeout, move_timeout(abs(raw - current), speed))
                commands.append(dict(axis=axis, target=raw, speed=speed, travel=self.travel[axis]))
            else:
                timeout = max(timeout, move_timeout(SERVO_LIMITS[axis][0], 15.0))
                commands.append(dict(axis=axis, target=target, speed=15.0))
        self.remote.send("pose", targets=commands)
        self.commanded.update(targets)
        self.pending = {command["axis"]: command["target"] for command in commands}
        self.servo_confirmed.clear()
        self.deadline = now + timeout + 1.0
        self.report(f"Waypoint: {stage}")

    def stop(self, message):
        for key in list(self.stream.started):
            self.stream.forget(key)
        self.stages = None
        self.pending.clear()
        self.feedback_axes = set()
        self.enable_deadline = None
        self.state = "disabling"
        self.remote.send("disable_motion")
        self.report(message + (" Repeat manual homing before another run." if self.home_used else ""))

    def tick(self):
        now = monotonic()
        exited = self.remote.process.poll() is not None
        for event in self.remote.drain(child_exited=exited):
            kind, axis = event["event"], event.get("axis")
            if self.home and kind == "angle" and axis in AXES:
                # The twin consumes signed deltas. Keep raw CAN targets for reached events.
                event = dict(event, angle=event["angle"] - self.zeros[axis])
            if kind in {"angle", "servo_pwm"}:
                self.readings[axis] = event, now
            if kind == "ready":
                if (event["version"] != SERVO_JOG_PROTOCOL_VERSION
                        or self.home and event.get("mug_home") is not True):
                    raise ValueError("Update the offline Orin kit to match this Control Center.")
                self.stream.supported = event.get("streaming") is True
                self.connected = True
                self.report(f"Orin connected. Confirm the {self.reference_name} pose before enabling.")
            elif kind == "stream_ack":
                self.stream.pending.pop(axis, None)
            elif kind == "motion_session":
                self.state = event["state"]
                if self.state == "enabled":
                    self.enable_deadline = None
                    self.report("Motion enabled. Ready for a confirmed command.")
                elif self.state == "disabled" and (self.stages is not None or self.enable_deadline is not None):
                    raise ValueError("The Orin motion session ended.")
            elif kind in {"error", "fault", "feedback_lost"}:
                raise ValueError(event["message"])
            elif kind == "log" and event.get("message"):
                print(event["message"], flush=True)
            if axis not in self.pending:
                continue
            target = self.pending[axis]
            if kind == "servo_pwm":
                low, high = event["lower"], event["upper"]
                pulse = pwm_from_angle(axis, target, low, high)
                if abs(event["pulse"] - pulse) <= PWM_TOLERANCE_US:
                    self.servo_confirmed.add(axis)
                else:
                    self.servo_confirmed.discard(axis)
            elif kind == "reached" and abs(event["target"] - target) <= 0.001:
                del self.pending[axis]
            elif kind == "stopped":
                if event["reason"] != "Timed servo STOP submitted" or axis not in self.servo_confirmed:
                    raise ValueError(f"{MOTOR_AXES[axis][0]}: {event['reason']}; waypoint unconfirmed.")
                del self.pending[axis]
        if exited:
            raise OSError("Orin disconnected.")
        self.remote.heartbeat()
        if self.enable_deadline is not None and now >= self.enable_deadline:
            raise ValueError("Orin did not enable the motion session.")
        if self.stages is not None:
            if any(now - self.readings[axis][1] >= FEEDBACK_TIMEOUT for axis in self.feedback_axes):
                raise ValueError("Required CAN feedback expired during the move.")
            if not self.pending:
                self.advance(now)
            elif now >= self.deadline:
                raise ValueError("Waypoint timed out.")
