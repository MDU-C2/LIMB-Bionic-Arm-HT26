# Majd, Christian
"""Export the small, offline AURORA kit for Orin."""

import argparse
from io import BytesIO
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from aurora.paths import RESOURCE_DIRECTORY
from aurora.recording.common import enable_ctrl_break_as_interrupt

README = """AURORA offline Orin kit

Requirements on Orin: Linux with SocketCAN, ip (iproute2), and Python 3.8+.
Copy this ZIP to Orin via USB or the local network. From its folder run:

    python3 -m zipfile -e AURORA-Orin-Offline.zip "$HOME/aurora-orin"
    python3 "$HOME/aurora-orin/robot_link.py" status --interface can0

Substitute the ZIP's actual name if it was renamed. The extraction directory
must be in the home of the Orin account used by the desktop app.
To update an existing kit, close the live bench panel and extract the new
ZIP into the same directory. The current kit reports when each axis reaches
its target so the desktop can enable the next jog.

If CAN is not configured, review agx_setup_can.sh before use. It is specific
to the supported Jetson AGX Orin device tree and changes hardware pinmux.
For an already configured CAN interface, skip setup. The project uses
1 Mbit/s, normal mode. See Instructions in the desktop app for the full guide.

For desktop control, use an existing SSH server on Orin and key-based login
over Ethernet or the private local network. Verify Orin's host key on the
desktop before using Robot. No internet, Python packages, or app install on
Orin are needed. ESP32 firmware is built and flashed from the desktop PC.

The status and feedback checks do not transmit on CAN. To listen for angles:

    python3 "$HOME/aurora-orin/robot_link.py" feedback --interface can0

The elbow test transmits echo probes
and requires elbow_can_test on the test board:

    python3 "$HOME/aurora-orin/robot_link.py" elbow --interface can0
"""


def bundle_bytes() -> bytes:
    scripts = RESOURCE_DIRECTORY / "scripts/orin"
    files = [
        Path(__file__).with_name("can_protocol.py"),
        Path(__file__).with_name("demo_sequence.py"),
        *(scripts / name for name in ("robot_link.py", "test_elbow_can.py", "agx_setup_can.sh")),
    ]
    contents = BytesIO()
    with ZipFile(contents, "w", compression=ZIP_DEFLATED) as archive:
        archive.writestr("README.txt", README)
        for path in files:
            data = path.read_bytes()
            if path.suffix == ".sh":
                data = data.replace(b"\r\n", b"\n")
            archive.writestr(path.name, data)
    return contents.getvalue()


def build_bundle(output: Path) -> None:
    data = bundle_bytes()
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("xb") as destination:
        try:
            destination.write(data)
        except BaseException:
            destination.close()
            output.unlink()
            raise
    print(f"Saved offline Orin kit: {output}", flush=True)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    enable_ctrl_break_as_interrupt(stdin_stop=True)
    try:
        build_bundle(args.output)
    except KeyboardInterrupt:
        return 130
    except OSError as error:
        print(f"Orin export failed: {error}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
