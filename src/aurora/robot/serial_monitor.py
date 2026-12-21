# Oskar Lind, Majd
"""Read ESP32 boot and CAN diagnostics without deliberately resetting the board."""

import argparse
import re
from threading import Event
from time import monotonic

from aurora.recording.common import enable_ctrl_break_as_interrupt

ANSI_COLOR = re.compile(r"\x1b\[[0-9;]*m")


RECONNECT_TIMEOUT = 15.0
RECONNECT_INTERVAL = 0.1


def _list_ports():
    from serial.tools.list_ports import comports

    try:
        return comports()
    except OSError:
        return []


def _usb_identity(port):
    if port.vid is None or port.pid is None:
        return None
    if port.serial_number:
        return port.vid, port.pid, "serial", port.serial_number
    if port.location:
        return port.vid, port.pid, "location", port.location
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    args = parser.parse_args(argv)
    try:
        import serial
    except ImportError:
        parser.exit(1, "The ESP32 monitor needs pyserial. Run AURORA Setup on this PC.\n")

    closing = Event()
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=closing.set)
    selected = next((port for port in _list_ports() if port.device.casefold() == args.port.casefold()), None)
    identity = _usb_identity(selected) if selected is not None else None
    port_name = args.port
    reconnect_until = None
    disconnected_error = None
    connected_once = False
    while not closing.is_set():
        if reconnect_until is not None:
            if monotonic() >= reconnect_until:
                parser.exit(
                    1, f"Could not reconnect to the device from {args.port}: {disconnected_error}\n",
                )
            if identity is not None:
                candidates = [port.device for port in _list_ports() if _usb_identity(port) == identity]
                if len(candidates) != 1:
                    closing.wait(RECONNECT_INTERVAL)
                    continue
                port_name = candidates[0]
        try:
            with serial.Serial(baudrate=115200, timeout=0.25, rtscts=False,
                               dsrdtr=False, exclusive=True) as port:
                port.dtr = False
                port.rts = False
                port.port = port_name
                port.open()
                if not connected_once:
                    connected_once = True
                    print(f"Listening on {port_name} at 115200 baud.", flush=True)
                while not closing.is_set():
                    line = port.read_until(size=4096)
                    if reconnect_until is not None:
                        print(f"Reconnected on {port_name} at 115200 baud.", flush=True)
                        reconnect_until = None
                    if line:
                        text = ANSI_COLOR.sub("", line.decode("utf-8", errors="replace")).rstrip("\r\n")
                        print(text, flush=True)
        except OSError as error:
            if not connected_once:
                parser.exit(1, f"Could not monitor {port_name}: {error}\n")
            if reconnect_until is None:
                disconnected_error = error
                reconnect_until = monotonic() + RECONNECT_TIMEOUT
                print(f"{port_name} disconnected: {error}. Waiting for the USB port to return.", flush=True)
            closing.wait(RECONNECT_INTERVAL)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
