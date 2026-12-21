#!/usr/bin/env python3
# Majd, Christian
"""Run the AURORA CAN tools over a local terminal or an SSH pipe."""

import argparse
import contextlib
import errno
import json
import math
import os
import re
import secrets
import select
import signal
import socket
import struct
import subprocess
import sys
from collections import Counter
from time import monotonic, sleep

from can_protocol import (
    ARRIVAL_TOLERANCE_DEG,
    AXES,
    CAN_FEEDBACK_WARNING_EXIT,
    DEFAULT_JOINT_SPEED_DPS,
    ELBOW_BLOCKED_STATES,
    ELBOW_STATE_ID,
    ELBOW_STATES,
    FEEDBACK_TIMEOUT,
    MAX_ABS_TARGET_DEG,
    MOTOR_AXES,
    SERVO_AXES,
    SERVO_JOG_ID,
    SERVO_JOG_PROTOCOL_VERSION,
    SERVO_LIMITS,
    SERVO_PWM_ID,
    SERVO_PWM_RANGE,
    STEP_COUNT_IDS,
    BenchMotion,
    joint_limits,
    move_timeout,
    payload,
    servo_jog_payload,
    servo_payload,
    to_can_angle,
)
from demo_sequence import (
    DEMO_AXES,
    DEMO_DEFAULTS,
    DEMO_PROTOCOL,
    FINGER_STOP,
    STOP_ACK,
    WRIST_STOP,
    build_sequence,
)
from test_elbow_can import BITRATE, FRAME, STANDARD_DATA_MASK, link_status, run_test

HEARTBEAT_TIMEOUT = 1.5
REPORT_AXES = {report: key for key, (_, _, _, report) in AXES.items()}
CAN_ERR_FLAG = 0x20000000
CAN_ERR_BUSOFF = 0x40
CAN_ERR_MASK = 0x1FFFFFFF
CAN_ERROR_CLASSES = (
    "TX timeout", "arbitration lost", "controller", "protocol", "transceiver",
    "no ACK", "bus-off", "bus error", "restarted", "error counters",
)
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_SAMPLE_LIMIT = 32
STOP_ATTEMPTS = 3
TX_CONFIRM_TIMEOUT = 0.1
TX_FRAME_INTERVAL = 0.003
SERVO_FRAME_INTERVAL = 0.015
FINGER_AXES = frozenset(SERVO_AXES) - {"wrist"}
TEMPORARY_TX_ERRORS = {errno.EAGAIN, errno.EWOULDBLOCK, errno.ENOBUFS}


MOTION_CONTROL_IDS = (0x23E, 0x25E, 0x27E)
MOTION_REPORT_IDS = (0x4AA, 0x4AB, 0x4AC)
MOTION_BOARD_NAMES = ("shoulder", "elbow", "hand")
ARM_STOP_ACK = {**STOP_ACK, "leftright": 0x3A1}
PROTECTED_MOVES = (0x220, 0x221, 0x222, 0x240, 0x260, 0x261, 0x262, 0x263, 0x264, 0x265, 0x270)


def motion_board(axis):
    if axis == "elbow":
        return 1
    return 2 if axis in SERVO_AXES else 0


class MotionSessionTransport:
    # Motion uses the fresh per-board session. Raw STOP remains available.

    def __init__(self, transmit, axes, publish):
        self.transmit = transmit
        self.boards = sorted({motion_board(axis) for axis in axes})
        self.publish = publish
        self.reports = {}
        self.tokens = {}
        self.confirming = set()
        self.ready = False
        self.deadline = 0.0
        self.next_keepalive = 0.0
        self.homing = False

    def report_state(self, state):
        self.publish("home_session" if self.homing else "motion_session", state=state)

    def _control(self, board, operation, token):
        self.transmit(MOTION_CONTROL_IDS[board], bytes((operation,)) + token.to_bytes(3, "little"))

    def enable(self, now, *, homing=False):
        if self.tokens:
            raise ValueError("Motion is already enabled or waiting for the ESP32s.")
        expected = {}
        for board in self.boards:
            if homing and board == 2:
                continue  # First hand enable can apply startup PWM.
            token, enabled, stamp = self.reports.get(board, (0, False, -math.inf))
            if now - stamp >= 0.8 or enabled:
                raise ValueError(
                    f"Waiting for a fresh disabled state from the {MOTION_BOARD_NAMES[board]} ESP32. "
                    "All selected boards need the motion-session firmware."
                )
            expected[board] = token
        self.homing = homing
        self.tokens = expected
        self.deadline = now + 1.0
        self.next_keepalive = now + 0.2
        self.report_state("enabling")
        for board, token in expected.items():
            self._control(board, 1, token)

    def disable(self):
        tokens, self.tokens = self.tokens, {}
        self.confirming.clear()
        self.ready = False
        for board, token in tokens.items():
            self._control(board, 3, token)
        self.report_state("disabled")
        self.homing = False

    def observe(self, frame, now):
        if len(frame) != FRAME.size:
            return
        ident, size, data = FRAME.unpack(frame)
        if ident not in MOTION_REPORT_IDS or size != 5 or data[0] != 2 or data[1] > 2:
            return
        board = MOTION_REPORT_IDS.index(ident)
        token = int.from_bytes(data[2:5], "little")
        if not token:
            return
        state = data[1]
        previous = self.reports.get(board)
        if (previous and board in self.boards and board < 2 and not self.tokens and state == 0
                and previous[1] == 0 and (previous[0] != token or now - previous[2] >= .8)):
            raise RuntimeError("Arm controller restarted or went silent. Reconnect and verify the reference.")
        self.reports[board] = token, state, now
        if board in self.tokens and board not in self.confirming and state == 2:
            self.tokens[board] = token
            self.confirming.add(board)
            if self.confirming == self.tokens.keys():
                for participant, challenge in self.tokens.items():
                    self._control(participant, 2, challenge)
            return
        if board in self.tokens and (token != self.tokens[board] or (self.ready and state != 1)):
            self.ready = False
            raise RuntimeError(f"{MOTION_BOARD_NAMES[board].capitalize()} ESP32 lost its motion session. Reopen the panel to enable again.")
        if self.tokens and not self.ready and self.confirming == self.tokens.keys() and all(
            self.reports.get(board, (0, 0, 0))[:2] == (expected, 1)
            for board, expected in self.tokens.items()
        ):
            self.ready = True
            self.report_state("enabled")

    def tick(self, now):
        if not self.tokens:
            return
        if self.ready:
            if any(now - self.reports[board][2] >= 0.8 for board in self.tokens):
                self.ready = False
                raise RuntimeError("An ESP32 stopped reporting its motion session. Reopen the panel to enable again.")
        elif now >= self.deadline:
            self.disable()
            self.publish("error", message="Motion enable timed out. Check that all ESP32s report the updated firmware.")
            return
        if now >= self.next_keepalive:
            if self.confirming == self.tokens.keys():
                for board in self.tokens:
                    self._control(board, 2, self.tokens[board])
            self.next_keepalive = now + 0.2

    def __call__(self, ident, data):
        if ident in PROTECTED_MOVES:
            if not self.ready:
                raise ValueError("Enable motion in AURORA before sending a target.")
            board = 0 if ident <= 0x222 else 1 if ident == 0x240 else 2
            if board not in self.tokens:
                raise ValueError("Controller is outside the active motion session.")
            ident = CAN_EFF_FLAG | (self.tokens[board] << 5) | PROTECTED_MOVES.index(ident)
        self.transmit(ident, data)


def bind_feedback_socket(bus, interface, axes, extra_ids=()):
    """Receive only selected joint data frames and controller bus-off events."""
    identifiers = [AXES[key][3] for key in axes if key in AXES]
    identifiers.extend(STEP_COUNT_IDS[key] for key in axes if key in STEP_COUNT_IDS)
    if "elbow" in axes:
        identifiers.append(ELBOW_STATE_ID)
    filters = b"".join(
        struct.pack("=II", ident, STANDARD_DATA_MASK) for ident in (*identifiers, *extra_ids)
    )
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack("=I", CAN_ERR_BUSOFF))
    bus.bind((interface,))


class ConfirmedCanTransmitter:
    """Keep at most one frame awaiting the driver's transmit echo."""

    def __init__(self, bus, interface, axes):
        self.bus = bus
        self.interface = interface
        self.pending = None
        self.next_send = 0.0
        self.servo_ids = {FINGER_STOP, SERVO_JOG_ID}
        ids = {FINGER_STOP, *MOTION_CONTROL_IDS}
        if any(axis in SERVO_AXES for axis in axes):
            ids.add(SERVO_JOG_ID)
        for axis in axes:
            move_id, stop_id = MOTOR_AXES[axis][1:3]
            ids.update((move_id, stop_id))
            if axis in SERVO_AXES:
                self.servo_ids.update((move_id, stop_id))
        filters = b"".join(struct.pack("=II", ident, STANDARD_DATA_MASK) for ident in sorted(ids))
        filters += struct.pack("=II", CAN_EFF_FLAG, CAN_EFF_FLAG | CAN_RTR_FLAG)
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 1)
        bus.bind((interface,))
        bus.setblocking(False)

    def confirm(self, timeout):
        pending = self.pending
        deadline = monotonic() + timeout
        while True:
            readable, _, _ = select.select([self.bus], [], [], max(0.0, deadline - monotonic()))
            if not readable:
                break
            try:
                received, _, flags, _ = self.bus.recvmsg(FRAME.size)
            except BlockingIOError:
                break
            if flags & socket.MSG_CONFIRM and received == pending:
                self.pending = None
                return
            if monotonic() >= deadline:
                break
        ident = FRAME.unpack(pending)[0]
        raise TimeoutError(
            errno.ETIMEDOUT,
            f"{self.interface} did not confirm CAN TX 0x{ident:03X}. "
            "Motor commands suspended. Close the panel and clear CAN with motor-driver power off.",
        )

    def __call__(self, ident, data):
        if self.pending is not None:
            # A late echo can make room for a cleanup STOP. Never enqueue behind an unconfirmed frame.
            self.confirm(0.0)
        delay = self.next_send - monotonic()
        if delay > 0:
            sleep(delay)
        frame = FRAME.pack(ident, len(data), data)
        if self.bus.send(frame) != FRAME.size:
            raise OSError("Incomplete CAN frame transmission")
        self.pending = frame
        self.next_send = monotonic() + (
            SERVO_FRAME_INTERVAL if ident in self.servo_ids else TX_FRAME_INTERVAL
        )
        self.confirm(TX_CONFIRM_TIMEOUT)


def is_bus_off(frame):
    if len(frame) != FRAME.size:
        return False
    ident = struct.unpack_from("=I", frame)[0]
    return ident & (CAN_ERR_FLAG | CAN_ERR_BUSOFF) == (CAN_ERR_FLAG | CAN_ERR_BUSOFF)


def decode_elbow_state(frame):
    if len(frame) == FRAME.size:
        ident, size, data = FRAME.unpack(frame)
        if ident == ELBOW_STATE_ID and size in (1, 5) and data[0] in ELBOW_STATES:
            steps = struct.unpack_from("<i", data, 1)[0] if size == 5 else None
            return ELBOW_STATES[data[0]], steps
    return None


def decode_step_count(frame):
    if len(frame) != FRAME.size:
        return None
    ident, size, data = FRAME.unpack(frame)
    if size != 8:
        return None
    for axis, step_id in STEP_COUNT_IDS.items():
        if ident == step_id:
            count, scale = struct.unpack("<if", data)
            if math.isfinite(scale) and scale > 0:
                return axis, count, scale
    return None


def decode_servo_pwm(frame):
    if len(frame) != FRAME.size:
        return None
    ident, size, data = FRAME.unpack(frame)
    if ident != SERVO_PWM_ID or size != 7:
        return None
    channel, pulse, lower, upper = struct.unpack_from("<BHHH", data)
    low, high = SERVO_PWM_RANGE
    if channel < len(SERVO_AXES) and low <= pulse <= high and low <= lower < upper <= high:
        return tuple(SERVO_AXES)[channel], pulse, lower, upper
    return None


def decode_angle(frame):
    if len(frame) != FRAME.size:
        return None
    ident, size, data = FRAME.unpack(frame)
    if ident not in REPORT_AXES or size != 4:
        return None
    (angle,) = struct.unpack_from("<f", data)
    if math.isfinite(angle):
        return REPORT_AXES[ident], angle
    return None


class Bench:
    """Check commands and keep stop timeouts on Orin independently of Tk."""

    def __init__(self, axes, transmit, emit, now):
        self.axes = frozenset(axes)
        self.transmit = transmit
        self.emit = emit
        self.heartbeat = now
        self.feedback = {}
        self.step_feedback = {}
        self.counts = {}
        self.last_change = now
        self.elbow_stamp = -math.inf
        self.active = {}
        self.servo_deadlines = {}
        self.elbow_report = None
        self.pose_axes = set()
        self.streaming = {}
        self.reported_at = {}

    def receive(self, frame, now):
        if is_bus_off(frame):
            raise RuntimeError("CAN controller entered BUS-OFF. Resume with a new bench session.")
        elbow_report = decode_elbow_state(frame)
        if elbow_report is not None and "elbow" in self.axes:
            self.elbow_stamp = now
            if elbow_report != self.elbow_report:
                self.elbow_report = elbow_report
                state, steps = elbow_report
                if steps is None:
                    self.emit("elbow_state", state=state)
                else:
                    self.emit("elbow_state", state=state, steps=steps)
            return
        steps = decode_step_count(frame)
        if steps is not None:
            axis, count, scale = steps
            if axis in self.axes:
                if self.counts.get(axis) != (count, scale):
                    self.last_change = now
                self.counts[axis] = count, scale
                self.step_feedback[axis] = scale, now
                self.emit("joint_steps", axis=axis, count=count, steps_per_degree=scale)
                motion = self.active.get(axis)
                if motion is not None and motion.target_steps == count:
                    del self.active[axis]
                    self.emit("reached", axis=axis, angle=count / scale, target=motion.target)
            return
        servo = decode_servo_pwm(frame)
        if servo is not None:
            axis, pulse, lower, upper = servo
            if axis in self.axes:
                self.emit("servo_pwm", axis=axis, pulse=pulse, lower=lower, upper=upper)
            return
        decoded = decode_angle(frame)
        if decoded is None or decoded[0] not in self.axes:
            return
        key, angle = decoded
        self.feedback[key] = (angle, now)
        motion = self.active.get(key)
        reached = (key not in self.streaming and motion is not None
                   and motion.target_steps is None and motion.reached(angle, now))
        if reached or now - self.reported_at.get(key, -math.inf) >= 0.1:
            self.reported_at[key] = now
            self.emit("angle", axis=key, angle=angle)
        if reached:
            del self.active[key]
            self.emit("reached", axis=key, angle=angle, target=motion.target)

    def stop(self, key):
        for attempt in range(STOP_ATTEMPTS):
            try:
                self.transmit(MOTOR_AXES[key][2], b"")
            except OSError as error:
                if error.errno not in TEMPORARY_TX_ERRORS or attempt + 1 == STOP_ATTEMPTS:
                    raise
                sleep(0.01)
            else:
                break
        self.streaming.pop(key, None)
        self.active.pop(key, None)
        self.servo_deadlines.pop(key, None)

    def stop_active(self):
        for key in dict.fromkeys((*self.active, *self.servo_deadlines)):
            try:
                self.stop(key)
            except OSError as error:
                print(f"STOP transmission failed for {key}: {error}", file=sys.stderr, flush=True)

    def check_elbow_state(self):
        if self.elbow_report and self.elbow_report[0] in ELBOW_BLOCKED_STATES:
            raise ValueError(f"Elbow reports {self.elbow_report[0]}. Restore its reference before restarting the elbow ESP32.")

    def prepare_move(self, data, now, *, streaming=False):
        key = data.get("axis")
        if not isinstance(key, str) or key not in self.axes:
            raise ValueError("Axis is not included in this bench session")
        if key in self.active and not (streaming and key in self.streaming):
            raise ValueError("Stop the current test before sending another target")
        target, speed = data.get("target"), data.get("speed")
        if type(target) not in (int, float) or type(speed) not in (int, float):
            raise ValueError("Target and speed must be numbers")
        if now - self.heartbeat >= HEARTBEAT_TIMEOUT:
            raise ValueError("The desktop connection has expired")
        if key in SERVO_AXES:
            body = servo_payload(key, target, speed)
            return key, body, None, move_timeout(SERVO_LIMITS[key][0], speed)
        if key == "elbow":
            self.check_elbow_state()
        angle, stamp = self.feedback.get(key, (math.nan, -math.inf))
        if now - stamp >= FEEDBACK_TIMEOUT or not math.isfinite(angle):
            raise ValueError("Waiting for fresh joint feedback")
        travel, speed_limit = joint_limits(
            key, data.get("travel", MAX_ABS_TARGET_DEG),
            data.get("speed_limit", DEFAULT_JOINT_SPEED_DPS),
        )
        body = payload(target, speed, travel=travel, speed_limit=speed_limit)
        if abs(angle) > travel and abs(target) >= abs(angle):
            raise ValueError("The target must move the joint back inside the selected range")
        timeout = move_timeout(abs(target - angle), speed)
        target_steps = data.get("target_steps")
        if target_steps is not None:
            scale, stamp = self.step_feedback.get(key, (0.0, -math.inf))
            if now - stamp >= FEEDBACK_TIMEOUT:
                raise ValueError(f"{AXES[key][0]}: waiting for fresh STEP reports.")
            if type(target_steps) is not int or abs(target * scale - target_steps) > 0.1:
                raise ValueError("STEP count does not match the joint target.")
        return key, body, BenchMotion(angle, target, now, timeout, target_steps=target_steps), timeout

    def submit_move(self, command, now):
        key, body, motion, timeout = command
        if motion is None:
            self.servo_deadlines[key] = now + timeout
        else:
            self.active[key] = motion
        self.transmit(MOTOR_AXES[key][1], body)

    def command(self, data, now):
        if not isinstance(data, dict):
            raise ValueError("Expected an object")
        operation = data.get("op")
        if operation == "heartbeat":
            if now - self.heartbeat >= HEARTBEAT_TIMEOUT:
                return False
            self.heartbeat = now
            return True
        if operation == "close":
            return False
        if operation == "pose":
            targets = data.get("targets")
            if not isinstance(targets, list) or not 1 <= len(targets) <= len(self.axes):
                raise ValueError("Enter targets for one or more enabled axes")
            commands = []
            keys = set()
            for target in targets:
                if not isinstance(target, dict):
                    raise ValueError("Invalid pose target")
                command = self.prepare_move(target, now)
                if command[0] in keys:
                    raise ValueError("Each pose axis must appear once")
                keys.add(command[0])
                commands.append(command)
            if keys & AXES.keys():
                if self.pose_axes & self.active.keys():
                    raise ValueError("Wait for the current coordinated arm pose to finish")
                self.pose_axes = keys
            else:
                self.pose_axes.difference_update(keys)
            for command in commands:
                self.submit_move(command, now)
            return True
        key = data.get("axis")
        if not isinstance(key, str) or key not in self.axes:
            raise ValueError("Axis is not included in this bench session")
        if operation == "stop":
            self.stop(key)
            self.emit("stopped", axis=key, reason="STOP frame submitted")
            return True
        if operation == "stream":
            if key not in AXES or key in self.pose_axes or "target_steps" in data:
                raise ValueError("Continuous control requires an independent arm joint.")
            command = self.prepare_move(data, now, streaming=True)
            angle, stamp = self.feedback[key]
            if now - stamp >= .35 or abs(data["target"] - angle) > min(5., .5 * data["speed"] + .2):
                raise ValueError("Continuous target exceeds the fresh feedback window.")
            deadline, origin, since = self.streaming.get(key, (now + .4, angle, now))
            if now >= deadline:
                raise ValueError("Continuous command expired.")
            if abs(angle - origin) >= .02:
                origin, since = angle, now
            self.streaming[key] = (now + .4, origin, since)
            self.submit_move(command, now)
            self.emit("stream_ack", axis=key)
            return True
        if operation == "servo_jog":
            if key not in SERVO_AXES or now - self.heartbeat >= HEARTBEAT_TIMEOUT:
                raise ValueError("Servo jog is unavailable.")
            if key in self.servo_deadlines:
                raise ValueError("Stop the timed servo move before jogging PWM.")
            body = servo_jog_payload(key, data.get("direction"), data.get("expanded"))
            self.transmit(SERVO_JOG_ID, body)
            return True
        if operation != "move":
            raise ValueError("Unknown bench command")
        command = self.prepare_move(data, now)
        if key in SERVO_AXES:
            self.pose_axes.discard(key)
        self.submit_move(command, now)
        return True

    def tick(self, now):
        for key, (deadline, _, since) in self.streaming.items():
            if now >= deadline or now - self.feedback[key][1] >= .35 or now - since >= 1.0:
                self.stop_active()
                raise RuntimeError("Continuous control expired or stopped progressing. Reconnect and verify the arm.")
        for key, motion in list(self.active.items()):
            angle, stamp = self.feedback[key]
            reason = None
            if now - stamp >= FEEDBACK_TIMEOUT:
                reason = f"Feedback timeout: last angle {angle:.2f}° from boot, {now - stamp:.1f}s old"
            elif motion.target_steps is not None and now - self.step_feedback[key][1] >= FEEDBACK_TIMEOUT:
                reason = "Feedback timeout: no fresh STEP count"
            elif now - motion.started_at >= motion.timeout:
                reason = motion.timeout_reason(angle)
            if reason:
                stopped = [key] if key not in self.pose_axes else list(
                    self.pose_axes & (self.active.keys() | self.servo_deadlines.keys())
                )
                for axis in stopped:
                    self.stop(axis)
                    axis_reason = reason if axis == key else f"Stopped with {AXES[key][0]} after its timeout"
                    self.emit("stopped", axis=axis, reason=axis_reason)
                break
        expired_servos = [key for key, deadline in self.servo_deadlines.items() if now >= deadline]
        grouped_fingers = FINGER_AXES.issubset(expired_servos)
        if grouped_fingers:
            self.transmit(FINGER_STOP, b"")
        for key in expired_servos:
            if grouped_fingers and key in FINGER_AXES:
                self.servo_deadlines.pop(key)
            else:
                self.stop(key)
            self.emit("stopped", axis=key, reason="Timed servo STOP submitted")
        self.pose_axes.intersection_update(self.active.keys() | self.servo_deadlines.keys())
        return now - self.heartbeat < HEARTBEAT_TIMEOUT


class ManualHoming:
    """Exclusive arm-only mode. Orin owns the target, pulse lifetime and STOP barrier."""

    def __init__(self, bench, session):
        self.bench, self.session = bench, session
        self.running = False
        self.held = self.pending = self.reference = None
        self.disarming = None
        self.passive_tokens = {}
        self.tickets = {}
        self.next_prompt = 0.0
        self.limit_reached = False

    def check_feedback(self, now):
        b = self.bench
        b.check_elbow_state()
        if now - b.elbow_stamp >= .65:
            raise ValueError("Waiting for fresh elbow state.")
        for axis in AXES:
            angle, stamp = b.feedback.get(axis, (0, -math.inf))
            _, steps_at = b.step_feedback.get(axis, (0, -math.inf))
            if now - stamp >= .3 or now - steps_at >= .65:
                raise ValueError(f"{AXES[axis][0]} needs fresh angles and STEP counts.")
            if abs(angle) > self.limits[axis][0] + .0001:
                raise ValueError(f"{AXES[axis][0]} is outside the configured boot travel.")

    def settled(self, now):
        b = self.bench
        return (not self.held and not self.pending and now - max(self.barrier, b.last_change) >= .6
                and all(abs(b.feedback[k][0] - count / scale) < .001
                        and min(b.step_feedback[k][1], b.feedback[k][1]) > self.barrier
                        for k, (count, scale) in b.counts.items()))

    def begin(self, data, now):
        b = self.bench
        if (self.running or self.disarming is not None or self.session.tokens or b.active or b.servo_deadlines
                or not AXES.keys() <= b.axes or data.get("bench_checked") is not True):
            raise ValueError("Check the bench and disable normal motion before manual homing.")
        caps = data.get("caps")
        if not isinstance(caps, dict) or caps.keys() != AXES.keys():
            raise ValueError("Homing requires all four arm caps.")
        self.limits = {k: joint_limits(k, data.get("travel"), caps[k]) for k in AXES}
        self.check_feedback(now)
        self.barrier = now
        self.limit_reached = False
        self.reference = None
        self.session.enable(now, homing=True)
        self.running = True

    def observe(self, frame, now):
        if self.pending and len(frame) == FRAME.size:
            ident, size, data = FRAME.unpack(frame)
            axis, token, _ = self.pending
            if ident == ARM_STOP_ACK[axis] and size == 4 and data[:4] == token:
                self.pending = None
                self.barrier = now

    def release(self, now):
        self.tickets.clear()
        if self.held:
            axis, _ = self.held
            token = struct.pack("<I", secrets.randbelow(0xFFFFFFFF) + 1)
            self.session(AXES[axis][2], token)
            self.pending = axis, token, now + .8
            self.held = None

    def abort(self, now):
        if self.running:
            try:
                self.release(now)
            finally:
                self.running = False
                self.pending = None
                self.session.disable()

    def idle_tokens(self, now):
        tokens = []
        for board in (0, 1):
            token, state, stamp = self.session.reports.get(board, (0, 1, 0))
            if state or now - stamp >= .8:
                return []
            tokens.append(token)
        return tokens

    def tick(self, now):
        # A partial plan must not enable an unused board, but its home must stay valid.
        if self.session.tokens:
            for board, expected in self.passive_tokens.items():
                token, state, stamp = self.session.reports[board]
                if state or token != expected or now - stamp >= .8:
                    raise RuntimeError("Idle arm board changed. Repeat manual homing.")
        if self.disarming is not None:
            tokens = self.idle_tokens(now)
            if now - self.disarming >= 1.5 or self.reference != self.bench.counts:
                raise RuntimeError("Homing disarm unconfirmed or counts changed. Home again.")
            if len(tokens) == 2:
                self.check_feedback(now)
                offsets = {k: c / s for k, (c, s) in self.reference.items()}
                self.bench.emit("home_complete", offsets=offsets, steps=self.reference, tokens=tokens)
                self.disarming = None
        if not self.running:
            return
        if not self.session.tokens:
            raise RuntimeError("Homing enable failed. Reconnect and verify the arm.")
        self.check_feedback(now)
        if self.pending and now >= self.pending[2]:
            raise RuntimeError("Homing STOP not acknowledged. Check the physical cutoff.")
        if self.held and any(self.bench.counts[k] != saved for k, saved in self.stationary.items()):
            raise RuntimeError("Another arm joint changed during homing. Check the arm.")
        if self.held and (now >= self.deadline or now >= self.progress_deadline):
            raise RuntimeError("Homing input expired or no STEP progress. Check the arm.")
        if self.session.ready and now >= self.next_prompt:
            # One-use Orin timestamps avoid clock synchronisation and stale SSH backlogs.
            self.next_prompt = now + .09
            self.tickets = {k: t for k, t in self.tickets.items() if now - t < .25}
            stable = not self.limit_reached and self.settled(now)
            if not stable and not self.held:
                self.tickets.clear()
            ticket = secrets.token_hex(8)
            if stable or self.held:
                self.tickets[ticket] = now
            self.bench.emit("home_prompt", ticket=ticket, settled=stable, moving=bool(self.held))

    def command(self, data, now):
        op = data.get("op")
        if op in {"home_cancel", "disable_motion", "stop"}:
            self.disarming = self.reference = None
            self.abort(now)
            self.bench.emit("home_cancelled")
            return
        if op == "home_release":
            self.limit_reached = False
            self.release(now)
            return
        if op == "home_hold" and self.limit_reached:
            return  # Ignore an in-flight reply until the desktop releases.
        if op not in {"home_hold", "home_confirm"} or not self.session.ready:
            raise ValueError("Only manual homing is available. Normal targets are locked.")
        self.tick(now)
        ticket = data.get("ticket")
        if not isinstance(ticket, str) or now - self.tickets.pop(ticket, -math.inf) >= .25:
            raise ValueError("Homing prompt expired. Check the local link.")
        if not self.held and not self.settled(now):
            raise ValueError("Wait for acknowledged STOP and stationary counts.")
        if op == "home_confirm":
            if self.held or data.get("marks_checked") is not True:
                raise ValueError("Release the control and check all four marks.")
            self.reference = self.bench.counts.copy()
            # Disarm rotates both controller challenges. Wait for their new idle reports.
            self.disarming = now
            self.abort(now)
            return
        axis, direction = data.get("axis"), data.get("direction")
        if not isinstance(axis, str) or axis not in AXES or type(direction) is not int or direction not in (-1, 1):
            raise ValueError("Choose one arm axis and direction.")
        angle = self.bench.feedback[axis][0]
        if not self.held:
            self.held = axis, direction
            self.origin = self.progress = angle
            self.stationary = {k: self.bench.counts[k] for k in AXES if k != axis}
            self.progress_deadline = now + 1.
        elif self.held != (axis, direction):
            raise ValueError("Release and wait for STOP before changing axis or direction.")
        sign = to_can_angle(axis, direction)
        if sign * (angle - self.progress) < -.01:
            raise ValueError("Unexpected homing direction.")
        if sign * (angle - self.progress) >= .005:
            self.progress = angle
            self.progress_deadline = now + 1.
        travel, cap = self.limits[axis]
        speed = min(1., cap)
        remaining = min(2. - sign * (angle - self.origin), travel - sign * angle)
        if remaining <= .01:
            self.limit_reached = True
            self.release(now)
            self.bench.emit("home_limit")
            return
        # A dropped link leaves at most a short absolute target, never a velocity command.
        target = angle + sign * min(.2, remaining)
        self.deadline = now + .32
        self.session(AXES[axis][1], payload(target, speed, travel=travel, speed_limit=cap))

    def check_enable(self, now, mug=None):
        if self.disarming is not None:
            raise ValueError("Waiting for homing disarm.")
        self.passive_tokens = {}
        if mug is not None:
            tokens = self.idle_tokens(now)
            if len(tokens) != 2 or tokens != mug["tokens"]:
                raise ValueError("Arm session changed or missing. Repeat manual homing.")
            for k in AXES.keys() & self.bench.axes:
                if (self.bench.counts.get(k) != tuple(mug["steps"][k])
                        or now - self.bench.step_feedback[k][1] >= .65):
                    raise ValueError("Arm counts changed or stale. Repeat manual homing.")
            self.passive_tokens = {i: t for i, t in enumerate(tokens) if i not in self.session.boards}
        if self.reference is not None:
            self.check_feedback(now)
            if self.reference != self.bench.counts or not self.settled(now):
                raise ValueError("Counts changed after homing. Check the marks and home again.")


def emit(event, **fields):
    line = json.dumps({"event": event, **fields}, allow_nan=False).encode("utf-8") + b"\n"
    if os.write(sys.stdout.fileno(), line) != len(line):
        raise OSError("Incomplete desktop status write")


class DemoBench(Bench):
    """Run the gesture on Orin with the same watchdog as the manual bench."""

    def __init__(self, axes, transmit, publish, now):
        super().__init__(axes, transmit, self.bench_event, now)
        self.publish = publish
        self.steps = None
        self.step = None
        self.deadline = 0.0
        self.token = None
        self.armed_axis = None
        self.used = False

    def bench_event(self, event, **fields):
        self.publish(event, **fields)
        if event == "stopped":
            raise RuntimeError(fields["reason"])
        if event == "reached":
            self.step = None

    def command(self, data, now):
        operation = data.get("op") if isinstance(data, dict) else None
        if operation in ("heartbeat", "close"):
            return super().command(data, now)
        if operation == "stop_demo":
            self.stop_active()
            return False
        if operation != "start_demo" or self.used:
            raise ValueError("Start a fresh demo session after restoring the reference pose.")
        if now - self.heartbeat >= HEARTBEAT_TIMEOUT:
            return False
        self.check_elbow_state()
        for axis in DEMO_AXES:
            angle, stamp = self.feedback.get(axis, (math.nan, -math.inf))
            if now - stamp >= FEEDBACK_TIMEOUT:
                raise ValueError(f"Waiting for fresh angle estimates from {AXES[axis][0]}.")
            if abs(angle) > ARRIVAL_TOLERANCE_DEG:
                raise ValueError(f"{AXES[axis][0]} needs to be at its firmware 0° reference.")
        targets = data.get("targets")
        if not isinstance(targets, dict) or set(targets) != set(DEMO_DEFAULTS):
            raise ValueError("Provide targets for each demo axis.")
        if any(type(value) not in (int, float) for value in targets.values()):
            raise ValueError("Targets must be numbers.")
        self.steps = iter(tuple(build_sequence(targets, data.get("finger_limits"))))
        self.used = True
        self.publish("progress", message="Demo started.")
        return True

    def receive(self, frame, now):
        super().receive(frame, now)
        if self.token is None or len(frame) != FRAME.size:
            return
        ident, size, data = FRAME.unpack(frame)
        if (
            ident == STOP_ACK[self.step.axis]
            and size == len(self.token)
            and data[:size] == self.token
        ):
            self.token = None
            self.step = None
            self.armed_axis = None

    def tick(self, now):
        if not super().tick(now):
            return False
        if self.steps is None:
            return True
        if self.step is not None:
            if self.step.kind == "timed" and now >= self.deadline:
                self.step = None
            elif self.token is not None and now >= self.deadline:
                raise RuntimeError(
                    f"No matching STOP acknowledgement for {AXES[self.step.axis][0]}."
                )
            else:
                return True
        self.step = next(self.steps, None)
        if self.step is None:
            self.steps = None
            self.publish(
                "complete", message="Thumbs-up sequence finished. Servo position is unmeasured."
            )
            return True
        kind, label, axis, target, frames, delay = self.step
        self.publish("progress", message=label)
        if kind == "move":
            try:
                self.armed_axis = axis
                super().command(
                    {"op": "move", "axis": axis, "target": to_can_angle(axis, target), "speed": 1.0}, now,
                )
            except ValueError as error:
                raise RuntimeError(f"{AXES[axis][0]}: {error}") from error
        elif kind == "stop":
            self.armed_axis = axis
            self.token = struct.pack("<I", secrets.randbelow(0xFFFFFFFF) + 1)
            self.transmit(AXES[axis][2], self.token)
            self.deadline = now + 1.0
        else:
            for ident, data in frames:
                self.transmit(ident, data)
            self.deadline = now + delay
        return True

    def stop_active(self):
        if self.steps is None:
            return
        self.steps = None
        failures = []
        if self.armed_axis is not None:
            try:
                self.stop(self.armed_axis)
            except OSError as error:
                failures.append(f"{AXES[self.armed_axis][0]}: {error}")
        for ident in (WRIST_STOP, FINGER_STOP):
            try:
                self.transmit(ident, b"")
            except OSError as error:
                failures.append(f"0x{ident:03X}: {error}")
        if failures:
            self.publish("fault", message="STOP transmission failed: " + "; ".join(failures))
        else:
            self.publish("progress", message="STOP requested for active axes. Verify at the arm.")


def read_transmit_queue(interface):
    """Read Linux queue counters without sending CAN frames."""
    try:
        output = subprocess.check_output(
            ["tc", "-s", "qdisc", "show", "dev", interface],
            text=True, timeout=0.25, stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    sent = re.search(r"Sent\s+\d+\s+bytes\s+(\d+)\s+pkt\s+\(dropped\s+(\d+)", output)
    backlog = re.search(r"backlog\s+\S+\s+(\d+)p", output)
    if sent and backlog:
        return int(sent[1]), int(sent[2]), int(backlog[1])
    return None


def require_transmit_progress(interface):
    queue = read_transmit_queue(interface)
    if queue is None or queue[2] == 0:
        return
    sleep(0.06)
    second = read_transmit_queue(interface)
    if second is not None and second[2] > 0 and second[0] == queue[0]:
        raise ValueError(
            f"{interface} transmit queue is stalled ({second[2]} pending, {second[1]} dropped). "
            "Close the motor panel and use Restart CAN with motor-driver power off."
        )


def run_bench(interface, axes, *, demo=False):
    state, rate, modes, _, _ = link_status(interface)
    restricted_modes = modes & {"LOOPBACK", "LISTEN-ONLY"}
    listen_states = (
        {"ERROR-ACTIVE"} if demo else {"ERROR-ACTIVE", "ERROR-WARNING", "ERROR-PASSIVE", "BUS-OFF"}
    )
    if state not in listen_states or rate != BITRATE or restricted_modes:
        mode = ", ".join(sorted(restricted_modes)) or "normal mode"
        raise RuntimeError(
            f"{interface} is {state} at {rate} bit/s ({mode}). "
            "Live motor control requires ERROR-ACTIVE at 1 Mbit/s in normal mode."
        )
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can, socket.socket(
        socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW
    ) as tx_can:
        # Observe the complete pose, including passive joints. Only tx_axes
        # participate in the watchdog, command validation and enable handshake.
        extra_ids = (*ARM_STOP_ACK.values(), SERVO_PWM_ID)
        bind_feedback_socket(can, interface, AXES, (*extra_ids, *MOTION_REPORT_IDS))
        can.setblocking(False)
        # A stalled SSH output pipe must not keep the bench open or delay STOP.
        os.set_blocking(sys.stdout.fileno(), False)

        tx_axes = (*axes, *SERVO_AXES) if demo else axes
        transmit = ConfirmedCanTransmitter(tx_can, interface, tx_axes)
        session = MotionSessionTransport(transmit, tx_axes, emit)
        bench = (DemoBench if demo else Bench)(tx_axes, session, emit, monotonic())
        home = ManualHoming(bench, session)
        source = sys.stdin.fileno()
        pending = b""
        waiting_after_bus_off = state == "BUS-OFF"
        try:
            emit("ready", version=DEMO_PROTOCOL if demo else SERVO_JOG_PROTOCOL_VERSION,
                 can_state=state, motion_interlock=True, streaming=not demo, mug_home=True,
                 manual_homing=not demo and AXES.keys() <= bench.axes)
            while True:
                inputs, _, _ = select.select([source, can], [], [], .025 if home.running else .1)
                if can in inputs:
                    # Bound each drain so feedback cannot starve the desktop stop pipe.
                    for _ in range(100):
                        try:
                            frame = can.recv(FRAME.size)
                        except BlockingIOError:
                            break
                        if not demo and not (session.tokens or bench.active or bench.servo_deadlines) and is_bus_off(frame):
                            bench.feedback.clear()
                            bench.reported_at.clear()
                            if not waiting_after_bus_off:
                                emit("feedback_lost", message="CAN entered BUS-OFF. Waiting for new feedback.")
                            waiting_after_bus_off = True
                            continue
                        now = monotonic()
                        session.observe(frame, now)
                        home.observe(frame, now)
                        # Passive samples never enter Bench.feedback or the target queue.
                        passive = decode_step_count(frame) or decode_servo_pwm(frame)
                        if passive and passive[0] not in bench.axes:
                            key = passive[0]
                            if key in AXES:
                                emit("joint_steps", axis=key, count=passive[1],
                                     steps_per_degree=passive[2], passive=True)
                            else:
                                emit("servo_pwm", axis=key, pulse=passive[1], lower=passive[2],
                                     upper=passive[3], passive=True)
                            continue
                        bench.receive(frame, now)
                        if waiting_after_bus_off and bench.feedback:
                            waiting_after_bus_off = False
                if not bench.tick(monotonic()):
                    break
                session.tick(monotonic())
                home.tick(monotonic())
                if source in inputs:
                    block = os.read(source, 4096)
                    if not block:
                        break
                    pending += block
                    if len(pending) > 8192:
                        raise ValueError("Desktop command is too long")
                    while b"\n" in pending:
                        line, pending = pending.split(b"\n", 1)
                        command = operation = None
                        try:
                            command = json.loads(line)
                            operation = command.get("op") if isinstance(command, dict) else None
                            if operation in {"enable_motion", "move", "pose", "servo_jog", "start_demo", "stream",
                                             "home_begin", "home_hold"}:
                                if operation not in {"enable_motion", "home_begin"} and not session.ready:
                                    raise ValueError("Enable motion in AURORA before sending a target.")
                                current, current_rate, current_modes, _, _ = link_status(interface)
                                if (current != "ERROR-ACTIVE" or current_rate != BITRATE
                                        or current_modes & {"LOOPBACK", "LISTEN-ONLY"}):
                                    raise ValueError(f"{interface} is {current}. Wait for ERROR-ACTIVE before moving.")
                                require_transmit_progress(interface)
                            if (home.running or home.disarming is not None) and operation not in {"heartbeat", "close"}:
                                home.command(command, monotonic())
                            elif operation == "home_begin" and not demo:
                                home.begin(command, monotonic())
                            elif operation == "enable_motion":
                                home.check_enable(monotonic(), command.get("mug_home"))
                                session.enable(monotonic())
                                home.reference = None
                            elif operation == "disable_motion":
                                bench.stop_active()
                                session.disable()
                            elif not bench.command(command, monotonic()):
                                return
                        except (ValueError, OverflowError) as error:
                            if home.running:
                                raise RuntimeError(f"Manual homing interrupted. {error}") from error
                            if operation == "home_begin":
                                emit("home_cancelled", message=str(error))
                                continue
                            if isinstance(command, dict) and command.get("op") == "stream":
                                bench.stop_active()
                                session.disable()
                                raise RuntimeError(str(error)) from error
                            if isinstance(command, dict) and command.get("op") in {"move", "pose", "servo_jog"}:
                                targets = command.get("targets", []) if command["op"] == "pose" else [command]
                                attempted = [
                                    item["axis"] for item in targets
                                    if isinstance(item, dict) and isinstance(item.get("axis"), str)
                                ] if isinstance(targets, list) else []
                                emit("error", message=str(error), rejected=attempted)
                            else:
                                emit("error", message=str(error))
        except OSError as error:
            if error.errno == errno.ENOBUFS:
                queue = read_transmit_queue(interface)
                details = f" ({queue[2]} pending, {queue[1]} dropped)" if queue is not None else ""
                raise RuntimeError(f"{interface} transmit queue is full{details}") from error
            raise
        finally:
            try:
                home.abort(monotonic())
                bench.stop_active()
            finally:
                if session.tokens:
                    session.disable()


def print_can_snapshot(interface, heading):
    print(f"{heading} on {socket.gethostname()}")
    status = link_status(interface, show_details=True)
    queue = read_transmit_queue(interface)
    if queue is None:
        print("Linux TX queue: counters unavailable")
    else:
        sent, dropped, pending = queue
        print(f"Linux TX queue: {sent} sent, {dropped} dropped, {pending} pending")
    return status


def describe_can_frame(ident):
    if ident & CAN_ERR_FLAG:
        mask = ident & CAN_ERR_MASK
        classes = ", ".join(label for bit, label in enumerate(CAN_ERROR_CLASSES) if mask & (1 << bit))
        return f"error 0x{mask:03X} ({classes or 'unclassified'})"
    extended = bool(ident & CAN_EFF_FLAG)
    can_id = ident & (CAN_ERR_MASK if extended else 0x7FF)
    flags = " extended" if extended else ""
    if ident & CAN_RTR_FLAG:
        flags += " remote"
    return f"0x{can_id:0{8 if extended else 3}X}{flags}"


def watch_feedback(interface, axes):
    """Observe feedback frames without sending a CAN command."""
    state, rate, _, before, _ = print_can_snapshot(interface, "Before CAN capture")
    print(f"{interface}: {state} at {rate} bit/s. Listening for 3 seconds.", flush=True)
    observations = {key: [0, None, None] for key in axes}
    servo_counts = Counter()
    servo_readings = {}
    step_counts = Counter()
    step_readings = {}
    elbow_state = None
    data_ids = Counter()
    errors = Counter()
    samples = {}
    bus_off = False
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        can.setsockopt(
            socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack("=I", CAN_ERR_MASK)
        )
        can.bind((interface,))
        started = monotonic()
        deadline = started + 3.0
        while (remaining := deadline - monotonic()) > 0:
            can.settimeout(remaining)
            try:
                frame = can.recv(FRAME.size)
            except socket.timeout:  # noqa: UP041 - required on Python 3.8
                break
            if len(frame) != FRAME.size:
                continue
            ident, size, data = FRAME.unpack(frame)
            key = (ident, size)
            if len(samples) < CAN_SAMPLE_LIMIT and key not in samples:
                body = data[:size].hex(" ") if not ident & CAN_RTR_FLAG else ""
                samples[key] = (monotonic() - started, body)
            if ident & CAN_ERR_FLAG:
                errors[ident & CAN_ERR_MASK] += 1
                bus_off |= is_bus_off(frame)
                continue
            data_ids[ident, size] += 1
            elbow_state = decode_elbow_state(frame) or elbow_state
            step_report = decode_step_count(frame)
            if step_report is not None:
                axis, count, scale = step_report
                step_counts[axis] += 1
                step_readings[axis] = count, scale
            servo = decode_servo_pwm(frame)
            if servo is not None:
                axis, pulse, lower, upper = servo
                servo_counts[axis] += 1
                servo_readings[axis] = pulse, lower, upper
            decoded = decode_angle(frame)
            if decoded is not None and decoded[0] in observations:
                key, value = decoded
                stats = observations[key]
                stats[0] += 1
                if stats[1] is None:
                    stats[1] = value
                stats[2] = value
    for key, (count, first, last) in observations.items():
        label, _, _, ident = AXES[key]
        result = (
            f"{count} frames, {first:.2f} to {last:.2f} deg" if count else "no valid angle frames"
        )
        print(f"{label} (0x{ident:03X}): {result}")
        step_id = STEP_COUNT_IDS[key]
        if key in step_readings:
            count, scale = step_readings[key]
            print(f"  STEP count (0x{step_id:03X}): {step_counts[key]} frames, last {count:+d}, {scale:g} steps/deg")
        else:
            print(f"  STEP count (0x{step_id:03X}): no reports. This axis needs the step-reporting firmware.")
    if "elbow" in observations:
        if elbow_state:
            state, steps = elbow_state
            count = f", raw STEP count {steps:+d} from boot" if steps is not None else ""
            print(f"Elbow controller (0x4A5): {state}{count}")
        else:
            print("Elbow controller (0x4A5): no state report (older firmware may omit it)")
    if servo_readings:
        for axis, (label, _, _, _) in SERVO_AXES.items():
            if axis in servo_readings:
                pulse, lower, upper = servo_readings[axis]
                print(f"{label} PWM: {servo_counts[axis]} frames, last {pulse} us (firmware range {lower}–{upper} us)")
            else:
                print(f"{label} PWM: no valid report")
    else:
        print("Hand/wrist (0x4A4): no PWM reports. Older hand firmware uses timed commands without these reports.")
    print(f"Capture totals: {sum(data_ids.values())} data/remote frames, "
          f"{sum(errors.values())} error frames")
    for (ident, size), (seconds, body) in samples.items():
        count = data_ids[ident, size]
        if ident & CAN_ERR_FLAG:
            count = errors[ident & CAN_ERR_MASK]
        print(f"  +{seconds:.3f}s {describe_can_frame(ident)} DLC={size} "
              f"count={count} first={body or '-'}")
    omitted = len(data_ids.keys() - samples.keys()) + len(
        errors.keys() - {ident & CAN_ERR_MASK for ident, _ in samples if ident & CAN_ERR_FLAG}
    )
    if omitted:
        print(f"  {omitted} more frame types omitted from the sample")
    state, rate, modes, after, counters = print_can_snapshot(interface, "After CAN capture")
    changes = {key: after[key] - value for key, value in before.items()}
    print(f"CAN after listen: {state}, TX/RX errors {counters}, counter changes {changes}")
    if bus_off:
        print("CAN controller entered BUS-OFF during the check.", flush=True)
    has_angles = any(item[0] for item in observations.values())
    if not data_ids and not errors:
        print(
            "No traffic received on any CAN ID. Check ESP32/transceiver logic power and CAN wiring."
        )
    elif not (has_angles or servo_readings or step_readings):
        print("CAN activity was seen, but the selected axes sent no valid angle frames.")
    if (
        bus_off
        or state != "ERROR-ACTIVE"
        or rate != BITRATE
        or modes & {"LOOPBACK", "LISTEN-ONLY"}
        or not (has_angles or servo_readings or step_readings)
        or any(changes.get(key, 0) > 0 for key in ("re-started", "error-pass", "bus-off"))
    ):
        return 1
    if errors or any(changes.values()):
        print("CAN warning: feedback received and the controller is ERROR-ACTIVE, but errors occurred during capture.")
        return CAN_FEEDBACK_WARNING_EXIT
    return 0


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "elbow", "feedback", "bench", "demo"))
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--axes", nargs="+", choices=tuple(MOTOR_AXES), default=[])
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", args.interface):
        parser.error("Invalid Linux CAN interface name")
    if not 1 <= args.count <= 100:
        parser.error("Probe count must be between 1 and 100")
    if args.action == "bench" and not args.axes:
        parser.error("Choose at least one verified bench axis")
    if args.action == "feedback" and set(args.axes) - AXES.keys():
        parser.error("Servo axes do not publish angle feedback")
    if args.action in {"bench", "demo"}:
        for name in ("SIGTERM", "SIGHUP"):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), interrupt)
    try:
        if args.action == "status":
            state, rate, modes, totals, current = print_can_snapshot(args.interface, "CAN status")
            print(f"{args.interface}: {state} at {rate} bit/s")
            print(f"Modes: {', '.join(sorted(modes - {''})) or 'normal'}")
            print(f"TX/RX counters: {current or 'unavailable'}")
            print(f"Error totals: {totals}")
        elif args.action == "elbow":
            return run_test(args.count, args.interface)
        elif args.action == "feedback":
            return watch_feedback(args.interface, args.axes or AXES)
        elif args.action == "demo":
            run_bench(args.interface, DEMO_AXES, demo=True)
        else:
            run_bench(args.interface, args.axes)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        if args.action in {"bench", "demo"}:
            with contextlib.suppress(OSError):
                emit("fault", message=str(error))
        print(f"Orin CAN: {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
