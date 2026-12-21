# Majd
"""Read-only history of board outputs. Never a source of motion targets or limits."""

import json
import math
import sys
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from datetime import datetime, timezone
from hashlib import sha256
from time import monotonic
from uuid import uuid4

from aurora.json_utils import write_snapshot
from aurora.paths import REPOSITORY_ROOT
from aurora.robot.can_protocol import (
    AXES,
    ELBOW_BLOCKED_STATES,
    FEEDBACK_TIMEOUT,
    MOTOR_AXES,
    SERVO_AXES,
    SERVO_PWM_RANGE,
    from_can_angle,
)
from aurora.robot.servo_angles import angle_from_pwm

DIRECTORY = REPOSITORY_ROOT / ".aurora" / "joint-memory"
MOVES = {"move", "pose", "stream", "servo_jog", "start_demo"}
UNKNOWN, VERIFIED, ESTIMATED = "Unknown", "Verified", "Estimated"


def timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def memory_path(host, channel):
    key = sha256(f"{host}/{channel}".encode()).hexdigest()[:20]
    return DIRECTORY / f"{key}.json"


def number(value):
    return type(value) in (float, int) and abs(value) < 1e12


def read_snapshot(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("version") != 1:
        raise ValueError("Unrecognised joint memory file.")
    rows = data.get("joints")
    if (not isinstance(rows, dict) or set(rows) != set(MOTOR_AXES)
            or not all(isinstance(data.get(k), str) for k in ("host", "channel", "session", "saved_at"))
            or type(data.get("clean_exit")) is not bool):
        raise ValueError("Incomplete joint memory file.")
    for key, row in rows.items():
        if row is None:
            continue
        if (not isinstance(row, dict) or not number(row.get("degrees"))
                or not isinstance(row.get("at"), str) or not isinstance(row.get("session"), str)
                or row.get("status") not in (UNKNOWN, ESTIMATED, VERIFIED)):
            raise ValueError(f"Invalid saved joint data for {key}.")
        if "count" in row and (key not in AXES or type(row["count"]) is not int
                               or not number(row.get("scale")) or row["scale"] <= 0):
            raise ValueError(f"Invalid saved step count for {key}.")
        if key in SERVO_AXES and not valid_pwm(row):
            raise ValueError(f"Invalid saved PWM for {key}.")
    return data


def valid_pwm(event):
    pulse, low, high = (event.get(k) for k in ("pulse", "lower", "upper"))
    minimum, maximum = SERVO_PWM_RANGE
    return (all(type(v) is int for v in (pulse, low, high))
            and minimum <= pulse <= maximum and minimum <= low < high <= maximum)


def output_sample(event):
    """Normalise CAN signs to boot-relative operator degrees, retaining raw data."""
    axis, kind = event.get("axis"), event["event"]
    if axis in AXES and kind == "joint_steps":
        count, scale = event.get("count"), event.get("steps_per_degree")
        if type(count) is int and -(2**31) <= count < 2**31 and number(scale) and scale > 0:
            raw = count / scale
            if number(raw):
                return dict(degrees=from_can_angle(axis, raw), count=count, scale=scale, source="STEP")
    if axis in AXES and kind == "angle" and number(event.get("angle")):
        return dict(degrees=from_can_angle(axis, event["angle"]), source="CAN estimate")
    if axis in SERVO_AXES and kind == "servo_pwm" and valid_pwm(event):
        pulse, low, high = (event[k] for k in ("pulse", "lower", "upper"))
        return dict(degrees=angle_from_pwm(axis, pulse, low, high),
                    pulse=pulse, lower=low, upper=high, source="PWM")
    return None


class JointMemory:
    """One desktop connection. Only operator confirmation can arm a new session.

    Previous rows remain available for review. Session IDs distinguish missing
    reports from joints that actually reported the same value again.
    """

    def __init__(self, host, channel, axes):
        self.axes = frozenset(axes)
        self.path = memory_path(host, channel)
        self.previous = None
        self.error = ""
        try:
            old = read_snapshot(self.path)
            if (old["host"], old["channel"]) != (host, channel):
                raise ValueError("Joint memory belongs to a different connection.")
            self.previous = old
        except FileNotFoundError:
            pass
        except (OSError, ValueError) as exc:
            self.error = f"Cannot read joint memory: {exc}"
        self.data = dict(version=1, host=host, channel=channel, session=uuid4().hex,
                         clean_exit=False, joints=dict.fromkeys(MOTOR_AXES),
                         calibration={}, limits={}, speed_caps={})
        self.samples, self.stamps, self.step_stamps, self.angle_stamps = {}, {}, {}, {}
        self.encoders, self.times = {}, {}
        self.jogs = {}
        self.streams = set()
        self.blocked_elbow = False
        self.active = set()
        self.frozen = None
        self.confirmed = False
        self.started = False
        self.reason = "Check the physical reference before enabling."
        self.status = UNKNOWN
        self.dirty = self.urgent = False
        self.next_save = 0.
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="joint-memory")
        self.job = None

    def _mark(self, status, reason):
        self.status, self.reason = status, reason
        self.dirty = self.urgent = True

    def invalidate(self, reason):
        self._mark(UNKNOWN, reason)
        self._freeze()

    def _freeze(self):
        # A board can come back online reporting zero before the operator
        # rechecks the arm. Keep those live values out of the stored run.
        if self.confirmed:
            self.frozen = self._snapshot(monotonic(), False)
        self.confirmed = False

    def confirm(self, now):
        """Called only after explicit physical confirmation, never on a CAN zero."""
        missing = [k for k in self.axes & AXES.keys()
                   if not 0 <= now - self.angle_stamps.get(k, -math.inf) < FEEDBACK_TIMEOUT]
        if missing:
            raise OSError("Wait for fresh arm feedback, then check the reference again.")
        if self.blocked_elbow and "elbow" in self.axes:
            raise OSError("Elbow estimate lost. Restore its supported reference before enabling.")
        self.started = self.confirmed = True
        self.frozen = None
        self.active.clear()
        self.jogs.clear()
        self.streams.clear()
        self._mark(VERIFIED, "Physical reference confirmed by operator.")
        self.data["confirmed_at"] = timestamp()
        self.data["reference"] = {key: self.samples[key]["degrees"]
                                  for key in self.axes & AXES.keys()}
        self.flush(now)

    def set_calibration(self, zeros, servo_zeros, references, limits, caps):
        # A working zero and a taught-limit reference can differ. These fields
        # are historical only. A new session starts with empty live offsets.
        snapshot = dict(arm_zero_can_deg=dict(zeros), servo_zero_deg=dict(servo_zeros),
                        reference_can_deg=dict(references))
        if (snapshot, limits, caps) != (self.data["calibration"], self.data["limits"], self.data["speed_caps"]):
            self.data.update(calibration=snapshot, limits=deepcopy(limits), speed_caps=dict(caps))
            self.dirty = True

    def command(self, operation, fields):
        if operation in MOVES or operation == "enable_motion":
            if not self.confirmed:
                raise OSError("Check the physical reference and enable motion again.")
            if operation == "enable_motion":
                if self.axes & SERVO_AXES.keys():
                    self._mark(ESTIMATED, "Hand enable may apply startup PWM.")
                return
            keys = (self.axes if operation == "start_demo" else
                    {row["axis"] for row in fields["targets"]} if operation == "pose"
                    else {fields["axis"]})
            new = not self.active.issuperset(keys)
            self.active.update(keys)
            if operation == "stream":
                self.streams.update(keys)
            if operation == "servo_jog":
                key = fields["axis"]
                self.jogs[key] = (self.samples.get(key, {}).get("pulse"), fields["direction"])
            if new:
                self._mark(ESTIMATED, "Movement pending.")
        elif operation in ("stop_demo", "disable_motion", "close"):
            if self.active:
                self.invalidate("Interrupted before completion.")
            else:
                self._freeze()
            self.dirty = self.urgent = True
        elif operation == "stop" and fields.get("axis") in self.active:
            if fields["axis"] in self.streams:
                self.streams.remove(fields["axis"])
            else:
                self.invalidate("Move interrupted. Check the physical reference.")

    def observe_encoder(self, axis, degrees, sample_time, now):
        """Extension point for a calibrated, independent joint sensor.

        Operator degrees relative to the same physical reference, monotonic
        timestamps on the host. A CAN step estimate never enters this method.
        """
        if (axis not in AXES or not number(degrees) or not number(sample_time)
                or not 0 <= now - sample_time < FEEDBACK_TIMEOUT
                or sample_time <= self.encoders.get(axis, (None, -math.inf))[1]):
            return False
        self.encoders[axis] = (degrees, sample_time)
        self.dirty = True
        return True

    def encoder_delta(self, axis, now):
        if axis not in self.encoders or axis not in self.samples:
            return None
        value, stamp = self.encoders[axis]
        if (abs(self.stamps[axis] - stamp) > .2
                or not 0 <= now - min(stamp, self.stamps[axis]) < FEEDBACK_TIMEOUT):
            return None
        return value - self.samples[axis]["degrees"]

    def observe(self, event, now):
        kind, axis = event["event"], event.get("axis")
        if kind in {"fault", "feedback_lost", "error"}:
            self.invalidate(event.get("message", "Link or motion fault."))
        elif kind == "elbow_state":
            self.blocked_elbow = event.get("state") in ELBOW_BLOCKED_STATES
            if self.blocked_elbow:
                self.invalidate("Elbow estimate lost.")
        elif kind == "encoder_sample" and axis in AXES:
            # Future adapter supplies calibrated degrees and measurement age
            # at receipt, separately from estimated CAN angle/STEP messages.
            age = event.get("age_s")
            if event.get("calibrated") is True and event.get("valid") is True and number(age):
                self.observe_encoder(axis, event.get("degrees"), now - age, now)
            else:
                self.encoders.pop(axis, None)
        elif kind == "motion_session" and event["state"] == "disabled":
            self.command("disable_motion", {})
        elif kind in {"reached", "complete", "stopped"}:
            if kind == "complete":
                self.active.clear()
            else:
                self.active.discard(axis)
                self.jogs.pop(axis, None)
            if kind == "stopped" and event["reason"] != "Timed servo STOP submitted":
                if event["reason"] != "STOP frame submitted":
                    self.invalidate(event["reason"])
                elif self.confirmed and not self.active:
                    self._mark(ESTIMATED, "STOP sent. Physical position unmeasured.")
            elif not self.active and self.confirmed:
                self._mark(ESTIMATED, "Controller sequence ended. Physical position unmeasured.")
            self.dirty = self.urgent = True
        elif kind in {"angle", "joint_steps", "servo_pwm"}:
            reading = output_sample(event)
            if reading is None:
                return
            if kind == "angle":
                self.angle_stamps[axis] = now
                if now - self.step_stamps.get(axis, -math.inf) < FEEDBACK_TIMEOUT:
                    return
            if kind == "joint_steps":
                self.step_stamps[axis] = now
            old = self.samples.get(axis)
            if kind == "servo_pwm" and axis in self.jogs:
                pulse, direction = self.jogs[axis]
                if pulse is not None and (reading["pulse"] - pulse) * direction > 0:
                    self.jogs.pop(axis)
                    self.active.discard(axis)
                    self.urgent = True
                    if not self.active and self.confirmed:
                        self._mark(ESTIMATED, "PWM change reported.")
            if old != reading:
                if old and self.confirmed and self.status == VERIFIED and old["degrees"] != reading["degrees"]:
                    self._mark(ESTIMATED, "Output changed after reference check.")
                self.dirty = True
            self.samples[axis], self.stamps[axis] = reading, now
            self.times[axis] = timestamp()

    def _snapshot(self, now, clean):
        doc = deepcopy(self.frozen or self.data)
        doc.update(saved_at=timestamp(), clean_exit=clean, status=self.status,
                   reason=self.reason, pending=sorted(self.active))
        if self.frozen is not None:
            return doc
        if self.previous:
            doc["joints"].update(self.previous["joints"])
        for axis, reading in self.samples.items():
            stamp = self.stamps[axis]
            state = self.status if 0 <= now - stamp < FEEDBACK_TIMEOUT else UNKNOWN
            if axis not in self.axes or axis in SERVO_AXES and state == VERIFIED:
                state = ESTIMATED if state != UNKNOWN else UNKNOWN
            row = dict(reading, status=state, session=doc["session"], at=self.times[axis])
            delta = self.encoder_delta(axis, now)
            if delta is not None:
                row.update(encoder_deg=self.encoders[axis][0], encoder_delta_deg=delta)
            doc["joints"][axis] = row
        return doc

    def _finish(self):
        if self.job is not None:
            try:
                self.job.result()
            except (OSError, ValueError) as exc:
                self.error = f"Joint memory not saved: {exc}"
                print(self.error, file=sys.stderr, flush=True)
                self.dirty = True
            self.job = None

    def flush(self, now, *, closing=False, clean=False):
        if self.confirmed and any(
                now - stamp >= FEEDBACK_TIMEOUT for axis, stamp in
                {**self.stamps, **self.angle_stamps}.items() if axis in self.axes):
            self.invalidate("Feedback expired. Check the physical reference.")
        if self.job is not None:
            if not closing and not self.job.done():
                return
            self._finish()
        if not self.started or not (closing or self.dirty and (self.urgent or now >= self.next_save)):
            return
        doc = self._snapshot(now, closing and clean and not self.active and self.status != UNKNOWN)
        self.job = self.writer.submit(write_snapshot, self.path, doc)
        self.dirty = self.urgent = False
        self.next_save = now + .25

    def close(self, clean):
        if not clean:
            self.invalidate("Orin connection lost.")
        self.command("close", {})
        self.flush(monotonic(), closing=True, clean=clean)
        self._finish()
        self.writer.shutdown()
