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
    ADJUSTABLE_LIMITS_PROTOCOL_VERSION,
    ARRIVAL_TOLERANCE_DEG,
    AXES,
    DEFAULT_JOINT_SPEED_DPS,
    FEEDBACK_TIMEOUT,
    MAX_ABS_TARGET_DEG,
    MOTOR_AXES,
    SERVO_AXES,
    SERVO_LIMITS,
    BenchMotion,
    joint_limits,
    move_timeout,
    payload,
    servo_payload,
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


def bind_feedback_socket(bus, interface, axes, extra_ids=()):
    """Receive only selected joint data frames and controller bus-off events."""
    identifiers = [AXES[key][3] for key in axes if key in AXES]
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
        self.servo_ids = {FINGER_STOP}
        ids = {FINGER_STOP}
        for axis in axes:
            move_id, stop_id = MOTOR_AXES[axis][1:3]
            ids.update((move_id, stop_id))
            if axis in SERVO_AXES:
                self.servo_ids.update((move_id, stop_id))
        filters = b"".join(struct.pack("=II", ident, STANDARD_DATA_MASK) for ident in sorted(ids))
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
        self.active = {}
        self.servo_deadlines = {}
        self.pose_axes = set()
        self.reported_at = {}

    def receive(self, frame, now):
        if is_bus_off(frame):
            raise RuntimeError("CAN controller entered BUS-OFF. Resume with a new bench session.")
        decoded = decode_angle(frame)
        if decoded is None or decoded[0] not in self.axes:
            return
        key, angle = decoded
        self.feedback[key] = (angle, now)
        motion = self.active.get(key)
        reached = motion is not None and motion.reached(angle, now)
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
        self.active.pop(key, None)
        self.servo_deadlines.pop(key, None)

    def stop_active(self):
        for key in dict.fromkeys((*self.active, *self.servo_deadlines)):
            try:
                self.stop(key)
            except OSError as error:
                print(f"STOP transmission failed for {key}: {error}", file=sys.stderr, flush=True)

    def prepare_move(self, data, now):
        key = data.get("axis")
        if not isinstance(key, str) or key not in self.axes:
            raise ValueError("Axis is not included in this bench session")
        if key in self.active:
            raise ValueError("Stop the current test before sending another target")
        target, speed = data.get("target"), data.get("speed")
        if type(target) not in (int, float) or type(speed) not in (int, float):
            raise ValueError("Target and speed must be numbers")
        if now - self.heartbeat >= HEARTBEAT_TIMEOUT:
            raise ValueError("The desktop connection has expired")
        if key in SERVO_AXES:
            body = servo_payload(key, target, speed)
            return key, body, None, move_timeout(SERVO_LIMITS[key][0], speed)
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
        return key, body, BenchMotion(angle, target, now, timeout), timeout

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
        if operation != "move":
            raise ValueError("Unknown bench command")
        command = self.prepare_move(data, now)
        if key in SERVO_AXES:
            self.pose_axes.discard(key)
        self.submit_move(command, now)
        return True

    def tick(self, now):
        for key, motion in list(self.active.items()):
            angle, stamp = self.feedback[key]
            reason = None
            if now - stamp >= FEEDBACK_TIMEOUT:
                reason = f"Feedback timeout: last angle {angle:.2f}° from boot, {now - stamp:.1f}s old"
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
        self.steps = iter(tuple(build_sequence(targets)))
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
                super().command({"op": "move", "axis": axis, "target": target, "speed": 1.0}, now)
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
        bind_feedback_socket(can, interface, axes, STOP_ACK.values() if demo else ())
        can.setblocking(False)
        # A stalled SSH output pipe must not keep the bench open or delay STOP.
        os.set_blocking(sys.stdout.fileno(), False)

        tx_axes = (*axes, *SERVO_AXES) if demo else axes
        transmit = ConfirmedCanTransmitter(tx_can, interface, tx_axes)
        bench = (DemoBench if demo else Bench)(axes, transmit, emit, monotonic())
        source = sys.stdin.fileno()
        pending = b""
        waiting_after_bus_off = state == "BUS-OFF"
        try:
            emit("ready", version=DEMO_PROTOCOL if demo else ADJUSTABLE_LIMITS_PROTOCOL_VERSION, can_state=state)
            while True:
                inputs, _, _ = select.select([source, can], [], [], 0.1)
                if not bench.tick(monotonic()):
                    break
                if can in inputs:
                    # Bound each drain so feedback cannot starve the desktop stop pipe.
                    for _ in range(100):
                        try:
                            frame = can.recv(FRAME.size)
                        except BlockingIOError:
                            break
                        if not demo and not (bench.active or bench.servo_deadlines) and is_bus_off(frame):
                            bench.feedback.clear()
                            bench.reported_at.clear()
                            if not waiting_after_bus_off:
                                emit("feedback_lost", message="CAN entered BUS-OFF. Waiting for new feedback.")
                            waiting_after_bus_off = True
                            continue
                        bench.receive(frame, monotonic())
                        if waiting_after_bus_off and bench.feedback:
                            waiting_after_bus_off = False
                if source in inputs:
                    block = os.read(source, 4096)
                    if not block:
                        break
                    pending += block
                    if len(pending) > 8192:
                        raise ValueError("Desktop command is too long")
                    while b"\n" in pending:
                        line, pending = pending.split(b"\n", 1)
                        command = None
                        try:
                            command = json.loads(line)
                            if not demo and isinstance(command, dict) and command.get("op") in {"move", "pose"}:
                                current, current_rate, current_modes, _, _ = link_status(interface)
                                if (current != "ERROR-ACTIVE" or current_rate != BITRATE
                                        or current_modes & {"LOOPBACK", "LISTEN-ONLY"}):
                                    raise ValueError(f"{interface} is {current}. Wait for ERROR-ACTIVE before moving.")
                                require_transmit_progress(interface)
                            if not bench.command(command, monotonic()):
                                return
                        except (ValueError, OverflowError) as error:
                            if isinstance(command, dict) and command.get("op") in {"move", "pose"}:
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
            bench.stop_active()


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
    elif not has_angles:
        print("CAN activity was seen, but the selected axes sent no valid angle frames.")
    return int(
        bus_off
        or state != "ERROR-ACTIVE"
        or rate != BITRATE
        or bool(modes & {"LOOPBACK", "LISTEN-ONLY"})
        or not has_angles
        or bool(errors)
        or any(changes.values())
    )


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
