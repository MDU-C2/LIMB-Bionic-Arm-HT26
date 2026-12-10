#!/usr/bin/env python3
# Jonas Gerne, Majd
"""Set up CAN0 on the Jetson AGX Orin and test the Bicep V3.0 CAN round trip."""

import argparse
import re
import secrets
import socket
import struct
import subprocess
from pathlib import Path
from time import monotonic, sleep

INTERFACE = "can0"
BITRATE = 1_000_000
REQUEST_ID = 0x555
REPLY_ID = 0x556
FRAME = struct.Struct("=IB3x8s")  # Linux struct can_frame
STANDARD_DATA_MASK = (
    0xC00007FF  # Match the 11 ID bits plus EFF and RTR. ERR selects the error-frame filter list.
)
ERROR_COUNTERS = ("re-started", "bus-errors", "error-warn", "error-pass", "bus-off")


def link_status(interface=INTERFACE, *, show_details=False):
    try:
        output = subprocess.check_output(
            ["ip", "-d", "-s", "link", "show", "dev", interface],
            text=True,
            stderr=subprocess.STDOUT,
            timeout=3,
        )
    except subprocess.CalledProcessError as error:
        raise RuntimeError(f"Cannot read {interface}: {error.output.strip()}") from error
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f"Timed out reading {interface}") from error
    if show_details:
        print(output.rstrip())
    config = re.search(r"\bcan\s+(?:<([^>]*)>\s+)?state (\S+)", output)
    bitrate = re.search(r"\bbitrate (\d+)", output)
    totals = re.search(
        r"re-started\s+bus-errors\s+arbit-lost\s+error-warn\s+error-pass\s+bus-off"
        r"\s+(\d+)\s+(\d+)\s+\d+\s+(\d+)\s+(\d+)\s+(\d+)",
        output,
    )
    if not (config and bitrate and totals):
        raise RuntimeError(
            f"Cannot read the {interface} CAN state, bitrate or error totals.\n{output}"
        )

    current = re.search(r"berr-counter tx (\d+) rx (\d+)", output)
    return (
        config[2],
        int(bitrate[1]),
        set((config[1] or "").split(",")),
        {name: int(totals[index]) for index, name in enumerate(ERROR_COUNTERS, 1)},
        tuple(map(int, current.groups())) if current else None,
    )


def exchange(bus, payload, timeout):
    bus.settimeout(timeout)
    size = len(payload)
    bus.send(FRAME.pack(REQUEST_ID, size, payload))
    deadline = monotonic() + timeout
    while (remaining := deadline - monotonic()) > 0:
        bus.settimeout(remaining)
        try:
            reply = bus.recv(FRAME.size)
        except socket.timeout:  # noqa: UP041 - required on Python 3.8
            return False
        if len(reply) == FRAME.size and FRAME.unpack(reply) == (REPLY_ID, size, payload):
            return True
    return False


def run_test(count, interface=INTERFACE):
    state, bitrate, modes, before, current = link_status(interface)
    print(
        f"Before: {state}, {bitrate} bit/s, TX/RX errors: {current}, totals: {before}", flush=True
    )
    if state != "ERROR-ACTIVE" or bitrate != BITRATE or modes & {"LOOPBACK", "LISTEN-ONLY"}:
        raise RuntimeError("CAN0 must be ERROR-ACTIVE at 1 Mbit/s in normal mode.")

    replies = 0
    problem = None
    try:
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
            bus.setsockopt(
                socket.SOL_CAN_RAW,
                socket.CAN_RAW_FILTER,
                struct.pack("=II", REPLY_ID, STANDARD_DATA_MASK),
            )
            bus.bind((interface,))
            for index in range(count):
                payload = secrets.token_bytes(8)
                if not exchange(bus, payload, timeout=1.0):
                    problem = f"No matching 0x{REPLY_ID:03X} reply for probe {index + 1}."
                    break
                replies += 1
                sleep(0.1)
    except OSError as exc:
        problem = f"SocketCAN I/O failed: {exc}"

    state, _, _, after, current = link_status(interface)
    delta = {name: after[name] - before[name] for name in ERROR_COUNTERS}
    print(f"After:  {state}, TX/RX errors: {current}, counter changes: {delta}", flush=True)
    print(f"Matching replies: {replies}/{count}", flush=True)
    if problem:
        print(problem, flush=True)
    if state != "ERROR-ACTIVE" or any(delta.values()) or (current and any(current)):
        print(
            "Check both transceiver supplies, common GND, CANH/CANL and termination (about 60 ohms with power off)."
        )
        return 1
    if problem:
        print("Check for the updated elbow firmware, then reset the elbow with CAN0 up and retry.")
        print("Use the elbow USB monitor to check whether CAN RX logs ID 0x555.")
        return 1
    print("PASS: Orin -> elbow -> Orin, with no new CAN errors.")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-setup", action="store_true", help="Use the existing CAN0 configuration."
    )
    parser.add_argument(
        "--count", type=int, default=10, help="Number of request/reply probes (default 10)."
    )
    parser.add_argument("--interface", default=INTERFACE, help="Local Linux CAN interface")
    parser.add_argument(
        "--status", action="store_true", help="Read status without setting up CAN or sending frames"
    )
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", args.interface):
        parser.error("Choose a valid Linux interface name")
    if args.interface != INTERFACE and not (args.status or args.no_setup):
        parser.error("Use --no-setup for an interface other than can0")
    if args.count < 1:
        parser.error("--count must be positive")
    if not hasattr(socket, "AF_CAN"):
        parser.error("run this script on the Jetson AGX Orin with Linux SocketCAN")
    try:
        if args.status:
            state, bitrate, modes, totals, current = link_status(args.interface)
            print(f"{args.interface}: {state} at {bitrate} bit/s")
            print(f"Modes: {', '.join(sorted(modes - {''})) or 'normal'}")
            print(f"TX/RX counters: {current or 'unavailable'}")
            print(f"Error totals: {totals}")
            return 0
        if not args.no_setup:
            setup = Path(__file__).with_name("agx_setup_can.sh").resolve()
            subprocess.run(["sh", str(setup), INTERFACE], check=True)
        return run_test(args.count, args.interface)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"FAIL: {exc}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
