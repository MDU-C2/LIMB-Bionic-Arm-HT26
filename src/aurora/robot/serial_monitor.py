# Oskar Lind, Majd
"""Read ESP32 boot and CAN diagnostics without deliberately resetting the board."""

import argparse
import re
from threading import Event

from aurora.recording.common import enable_ctrl_break_as_interrupt

ANSI_COLOR = re.compile(r"\x1b\[[0-9;]*m")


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
    try:
        with serial.Serial(baudrate=115200, timeout=0.25, rtscts=False, dsrdtr=False) as port:
            port.dtr = False
            port.rts = False
            port.port = args.port
            port.open()
            print(f"Listening on {args.port} at 115200 baud.", flush=True)
            while not closing.is_set():
                line = port.read_until(size=4096)
                if line:
                    text = ANSI_COLOR.sub("", line.decode("utf-8", errors="replace")).rstrip("\r\n")
                    print(text, flush=True)
    except OSError as error:
        parser.exit(1, f"Could not monitor {args.port}: {error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
