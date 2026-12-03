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
import select
import signal
import socket
import struct
import sys
from time import monotonic, sleep

from can_protocol import (
    AXES,
    BENCH_PROTOCOL_VERSION,
    FEEDBACK_TIMEOUT,
    MAX_STEP_DEG,
    MOTION_TIMEOUT,
    BenchMotion,
    payload,
)
from test_elbow_can import BITRATE, FRAME, STANDARD_DATA_MASK, link_status, run_test

HEARTBEAT_TIMEOUT = 1.5
REPORT_AXES = {report: key for key, (_, _, _, report) in AXES.items()}
CAN_ERR_FLAG = 0x20000000
CAN_ERR_BUSOFF = 0x40
STOP_ATTEMPTS = 3
TEMPORARY_TX_ERRORS = {errno.EAGAIN, errno.EWOULDBLOCK, errno.ENOBUFS}


def bind_feedback_socket(bus, interface, axes):
    """Receive only selected joint data frames and controller bus-off events."""
    filters = b"".join(struct.pack("=II", AXES[key][3], STANDARD_DATA_MASK) for key in axes)
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, struct.pack("=I", CAN_ERR_BUSOFF))
    bus.bind((interface,))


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
                self.transmit(AXES[key][2], b"")
            except OSError as error:
                if error.errno not in TEMPORARY_TX_ERRORS or attempt + 1 == STOP_ATTEMPTS:
                    raise
                sleep(0.01)
            else:
                break
        self.active.pop(key, None)

    def stop_active(self):
        for key in list(self.active):
            try:
                self.stop(key)
            except OSError as error:
                print(f"STOP transmission failed for {key}: {error}", file=sys.stderr, flush=True)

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
        key = data.get("axis")
        if not isinstance(key, str) or key not in self.axes:
            raise ValueError("Axis is not included in this bench session")
        if operation == "stop":
            self.stop(key)
            self.emit("stopped", axis=key, reason="STOP frame submitted")
            return True
        if operation != "move":
            raise ValueError("Unknown bench command")
        if key in self.active:
            raise ValueError("Stop the current test before sending another target")
        angle, stamp = self.feedback.get(key, (math.nan, -math.inf))
        if now - stamp >= FEEDBACK_TIMEOUT or not math.isfinite(angle):
            raise ValueError("Waiting for fresh joint feedback")
        target, speed = data.get("target"), data.get("speed")
        if type(target) not in (int, float) or type(speed) not in (int, float):
            raise ValueError("Target and speed must be numbers")
        body = payload(target, speed)
        if abs(target - angle) > MAX_STEP_DEG:
            raise ValueError("Target is too far from the reported joint angle")
        if now - self.heartbeat >= HEARTBEAT_TIMEOUT:
            raise ValueError("The desktop connection has expired")
        self.active[key] = BenchMotion(angle, target, now)
        self.transmit(AXES[key][1], body)
        return True

    def tick(self, now):
        for key, motion in list(self.active.items()):
            angle, stamp = self.feedback[key]
            reason = None
            if now - stamp >= FEEDBACK_TIMEOUT:
                reason = "Feedback timeout: no fresh joint angle"
            elif now - motion.started_at >= MOTION_TIMEOUT:
                reason = motion.timeout_reason(angle)
            if reason:
                self.stop(key)
                self.emit("stopped", axis=key, reason=reason)
        return now - self.heartbeat < HEARTBEAT_TIMEOUT


def emit(event, **fields):
    line = json.dumps({"event": event, **fields}, allow_nan=False).encode("utf-8") + b"\n"
    if os.write(sys.stdout.fileno(), line) != len(line):
        raise OSError("Incomplete desktop status write")


def run_bench(interface, axes):
    state, rate, modes, _, _ = link_status(interface)
    if state != "ERROR-ACTIVE" or rate != BITRATE or modes & {"LOOPBACK", "LISTEN-ONLY"}:
        raise RuntimeError(f"{interface} must be ERROR-ACTIVE at 1 Mbit/s in normal mode")
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        bind_feedback_socket(can, interface, axes)
        can.setblocking(False)
        # A stalled SSH output pipe must not keep the bench open or delay STOP.
        os.set_blocking(sys.stdout.fileno(), False)

        def transmit(ident, data):
            if can.send(FRAME.pack(ident, len(data), data)) != FRAME.size:
                raise OSError("Incomplete CAN frame transmission")

        bench = Bench(axes, transmit, emit, monotonic())
        source = sys.stdin.fileno()
        pending = b""
        try:
            emit("ready", version=BENCH_PROTOCOL_VERSION)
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
                        bench.receive(frame, monotonic())
                if source in inputs:
                    block = os.read(source, 4096)
                    if not block:
                        break
                    pending += block
                    if len(pending) > 8192:
                        raise ValueError("Desktop command is too long")
                    while b"\n" in pending:
                        line, pending = pending.split(b"\n", 1)
                        try:
                            if not bench.command(json.loads(line), monotonic()):
                                return
                        except (ValueError, OverflowError) as error:
                            emit("error", message=str(error))
        finally:
            bench.stop_active()


def watch_feedback(interface, axes):
    """Observe feedback frames without sending a CAN command."""
    state, rate, _, before, _ = link_status(interface)
    print(f"{interface}: {state} at {rate} bit/s. Listening for 3 seconds.", flush=True)
    observations = {key: [0, None, None] for key in axes}
    bus_off = False
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
        bind_feedback_socket(can, interface, observations)
        deadline = monotonic() + 3.0
        while (remaining := deadline - monotonic()) > 0:
            can.settimeout(remaining)
            try:
                frame = can.recv(FRAME.size)
            except socket.timeout:  # noqa: UP041 - required on Python 3.8
                break
            bus_off |= is_bus_off(frame)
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
        result = f"{count} frames, {first:.2f} to {last:.2f} deg" if count else "no valid angle frames"
        print(f"{label} (0x{ident:03X}): {result}")
    state, rate, modes, after, counters = link_status(interface)
    changes = {key: after[key] - value for key, value in before.items()}
    print(f"CAN after listen: {state}, TX/RX errors {counters}, counter changes {changes}")
    if bus_off:
        print("CAN controller entered BUS-OFF during the check.", flush=True)
    if not any(item[0] for item in observations.values()):
        print("No selected axis sent angle feedback. Check ESP32 and transceiver power and CAN wiring.")
    return int(
        bus_off
        or state != "ERROR-ACTIVE"
        or rate != BITRATE
        or bool(modes & {"LOOPBACK", "LISTEN-ONLY"})
        or not any(item[0] for item in observations.values())
        or any(changes.values())
    )


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "elbow", "feedback", "bench"))
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--axes", nargs="+", choices=tuple(AXES), default=[])
    args = parser.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", args.interface):
        parser.error("Invalid Linux CAN interface name")
    if not 1 <= args.count <= 100:
        parser.error("Probe count must be between 1 and 100")
    if args.action == "bench" and not args.axes:
        parser.error("Choose at least one verified bench axis")
    if args.action == "bench":
        for name in ("SIGTERM", "SIGHUP"):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), interrupt)
    try:
        if args.action == "status":
            state, rate, modes, totals, current = link_status(args.interface)
            print(f"{args.interface}: {state} at {rate} bit/s")
            print(f"Modes: {', '.join(sorted(modes - {''})) or 'normal'}")
            print(f"TX/RX counters: {current or 'unavailable'}")
            print(f"Error totals: {totals}")
        elif args.action == "elbow":
            return run_test(args.count, args.interface)
        elif args.action == "feedback":
            return watch_feedback(args.interface, args.axes or AXES)
        else:
            run_bench(args.interface, args.axes)
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError) as error:
        if args.action == "bench":
            with contextlib.suppress(OSError):
                emit("fault", message=str(error))
        print(f"Orin CAN: {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
