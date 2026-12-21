# Majd, Christian
"""Connect the desktop CAN controls to the offline kit on Orin."""

import argparse
import base64
import contextlib
import hashlib
import json
import re
import shlex
import shutil
import subprocess
import sys
import time
from queue import Empty, SimpleQueue
from threading import Thread

from aurora.paths import RESOURCE_DIRECTORY
from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.can_protocol import AXES, MOTOR_AXES, SERVO_AXES
from aurora.robot.joint_memory import JointMemory
from aurora.robot.orin_bundle import bundle_bytes
from aurora.robot.ssh_password import PasswordPrompt, read_password
from aurora.robot.taught_limits import load_profile

CAN_READY_SCRIPT = r"""
import re
import subprocess
import sys

def report_can_state(ip, interface):
    output = subprocess.check_output(
        [ip, "-d", "-s", "link", "show", "dev", interface], text=True, timeout=3,
    )
    print(output.rstrip(), flush=True)
    state = re.search(r"\bcan\s+(?:<[^>]*>\s+)?state (\S+)", output)
    observed = state[1] if state else "unknown"
    if observed != "ERROR-ACTIVE":
        sys.exit(
            interface + " remains " + observed +
            ". Check CAN feedback to see whether the ESP32s are sending frames."
        )
    print(interface + ": ERROR-ACTIVE. Check CAN feedback to confirm the ESP32s are sending.", flush=True)
"""

CAN_RESTART_SCRIPT = CAN_READY_SCRIPT + """
import json
import re
import shutil
import signal
import subprocess
import sys

interface = sys.argv[1]
using_password = sys.argv[2] == "password"
ip = shutil.which("ip")
sudo = shutil.which("sudo")
tc = shutil.which("tc")
if not ip or not sudo:
    sys.exit("Restart CAN requires ip and sudo on Orin.")
link = [ip, "-j", "-d", "link", "show", "dev", interface]
try:
    link_info = json.loads(subprocess.check_output(link, timeout=3))
    if len(link_info) != 1 or link_info[0].get("link_type") != "can":
        sys.exit("Choose a CAN interface. No link settings were changed.")
except (OSError, ValueError, subprocess.SubprocessError) as error:
    sys.exit("Unable to read the CAN interface: " + str(error))

def report_queue(when):
    pending = []
    if tc:
        try:
            output = subprocess.check_output(
                [tc, "-s", "qdisc", "show", "dev", interface], text=True, timeout=3,
            )
            pending = re.findall(r"\\bbacklog\\s+\\S+\\s+(\\d+)p\\b", output)
        except (OSError, subprocess.SubprocessError):
            pass
    counts = [int(value) for value in pending]
    if not counts:
        reading = "unavailable"
    elif not any(counts):
        reading = "empty (0 pending packets)"
    else:
        qualifier = "at least " if len(counts) > 1 else ""
        reading = qualifier + str(max(counts)) + " pending packet(s)"
    print("Linux TX queue " + when + " restart: " + reading, flush=True)

if using_password:
    password = sys.stdin.buffer.readline(4096)
    if not password or not password.endswith(b"\\n"):
        sys.exit("Missing Orin password.")
    auth = [sudo, "-S", "-p", ""]
else:
    password = b""
    auth = [sudo, "-n"]

report_queue("before")
# Finish reconfiguring even if the desktop closes its SSH connection.
for name in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
    signal.signal(name, signal.SIG_IGN)
if interface == "can0" and len(sys.argv) > 3:
    try:
        result = subprocess.run(
            auth + ["sh", "-c", sys.argv[3], "aurora-can", interface, "reload"],
            input=password, timeout=20,
        )
    except (OSError, subprocess.SubprocessError) as error:
        sys.exit("Could not reload mttcan: " + str(error))
    if result.returncode:
        sys.exit("Could not reload mttcan and configure can0. See the command output above.")
    report_queue("after")
    report_can_state(ip, interface)
    sys.exit(0)

observations = []
for state in ("down", "up"):
    print("+ sudo ip link set dev " + interface + " " + state, flush=True)
    try:
        result = subprocess.run(
            auth + [ip, "link", "set", "dev", interface, state],
            input=password, timeout=8,
        )
    except (OSError, subprocess.SubprocessError) as error:
        sys.exit("Could not bring CAN " + state + ": " + str(error))
    if result.returncode:
        sys.exit("Could not bring CAN " + state + ". Check sudo on Orin and verify link status.")
    try:
        flags = json.loads(subprocess.check_output(link, timeout=3))[0]["flags"]
        actual = "UP" if "UP" in flags else "DOWN"
    except (OSError, ValueError, IndexError, KeyError, subprocess.SubprocessError):
        actual = "unverified"
    observations.append(actual)

print(interface + " after down: " + observations[0], flush=True)
print(interface + " after up: " + observations[1], flush=True)
report_queue("after")
if observations != ["DOWN", "UP"]:
    sys.exit("The down/up transition could not be verified.")
report_can_state(ip, interface)
"""

CAN_START_SCRIPT = CAN_READY_SCRIPT + """
import shutil
import signal
import subprocess
import sys

sudo = shutil.which("sudo")
if not sudo:
    sys.exit("Start CAN requires sudo on Orin.")
password = b""
auth = [sudo, "-n"]
if sys.argv[1] == "password":
    password = sys.stdin.buffer.readline(4096)
    if not password.endswith(b"\\n"):
        sys.exit("Missing Orin password.")
    auth = [sudo, "-S", "-p", ""]
for name in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
    signal.signal(name, signal.SIG_IGN)
result = subprocess.run(auth + ["sh", "-c", sys.argv[2], "aurora-can", "can0"],
                        input=password, timeout=15)
if result.returncode:
    sys.exit(result.returncode)
report_can_state("ip", "can0")
"""

ORIN_INSTALL_SCRIPT = """
import hashlib
import io
import os
from pathlib import Path
import sys
import tempfile
from zipfile import ZipFile

bundle = sys.stdin.buffer.read(1000000)
if hashlib.sha256(bundle).hexdigest() != sys.argv[1]:
    sys.exit("Offline kit checksum mismatch.")
expected = {"README.txt", "robot_link.py", "can_protocol.py", "demo_sequence.py", "test_elbow_can.py", "agx_setup_can.sh"}
target = Path.home() / "aurora-orin"
if target.is_symlink() or (target.exists() and not target.is_dir()):
    sys.exit("Unexpected offline kit destination.")
with ZipFile(io.BytesIO(bundle)) as archive:
    if set(archive.namelist()) != expected or archive.testzip() is not None:
        sys.exit("Invalid offline kit.")
    with tempfile.TemporaryDirectory(prefix=".aurora-kit-", dir=target.parent) as scratch:
        staging = Path(scratch)
        for name in sorted(expected):
            (staging / name).write_bytes(archive.read(name))
        target.mkdir(exist_ok=True)
        for name in sorted(expected - {"robot_link.py"}) + ["robot_link.py"]:
            os.replace(str(staging / name), str(target / name))
        if any((target / name).read_bytes() != archive.read(name) for name in expected):
            sys.exit("Offline kit verification failed.")
print("Installed and verified the offline Orin kit in " + str(target), flush=True)
"""


ORIN_POSE_SCRIPT = r"""
import base64
import fcntl
import io
import runpy
import sys
import tempfile
from contextlib import nullcontext
from pathlib import Path
from zipfile import ZipFile

live = sys.argv[2] in {"bench", "demo"}
session = (Path.home() / ".aurora-motor-panel.lock").open("a") if live else nullcontext()
with session as lock:
    if live:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit("Close the existing motor session before opening another.")
        for command in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                arguments = command.read_bytes().split(b"\0")
            except OSError:
                continue
            if b"--live" in arguments and any(
                item.rsplit(b"/", 1)[-1] == b"motor_control.py" for item in arguments
            ):
                sys.exit("Close the existing live motor panel on Orin first.")
    with tempfile.TemporaryDirectory(prefix="aurora-pose-") as directory:
        with ZipFile(io.BytesIO(base64.b85decode(sys.argv[1]))) as kit:
            kit.extractall(directory)
        script = str(Path(directory) / "robot_link.py")
        sys.argv = [script, *sys.argv[2:]]
        sys.path.insert(0, directory)
        runpy.run_path(script, run_name="__main__")
"""


def validate_orin_host(host, *, password_auth=False):
    if not re.fullmatch(r"(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*", host):
        raise ValueError("Enter the Orin SSH alias or user@hostname/IP from your local network.")
    if password_auth and "@" not in host:
        raise ValueError(
            "Enter the Orin username and address as user@host when signing in with a password."
        )


def orin_command(host, action, interface, *, count=10, axes=(), password_auth=False, digest=""):
    validate_orin_host(host, password_auth=password_auth)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", interface):
        raise ValueError("Enter a valid CAN interface, for example can0.")
    if (
        action
        not in {"status", "feedback", "elbow", "bench", "demo", "restart", "start", "install"}
        or not 1 <= count <= 100
    ):
        raise ValueError("Invalid Orin action or probe count.")
    valid_axes = MOTOR_AXES if action == "bench" else AXES
    if (action == "bench" and not axes) or set(axes) - valid_axes.keys():
        raise ValueError("Choose verified bench axes.")
    ssh = shutil.which("ssh")
    if not ssh:
        raise ValueError("OpenSSH is missing on this computer.")
    command = [
        ssh,
        "-T",
        "-o",
        "BatchMode=no" if password_auth else "BatchMode=yes",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "ConnectTimeout=5",
        "-o",
        "ServerAliveInterval=2",
        "-o",
        "ServerAliveCountMax=2",
    ]
    if password_auth:
        command.extend(
            ["-o", "PreferredAuthentications=password", "-o", "NumberOfPasswordPrompts=1"]
        )
    if action == "restart":
        command.extend(
            [
                host,
                "python3",
                "-c",
                shlex.quote(CAN_RESTART_SCRIPT),
                interface,
                "password" if password_auth else "key",
            ]
        )
        if interface == "can0":
            setup = (RESOURCE_DIRECTORY / "scripts/orin/agx_setup_can.sh").read_text(encoding="utf-8")
            command.append(shlex.quote(setup))
        return command
    if action == "start":
        if interface != "can0":
            raise ValueError("Start CAN configures CAN0 on the Jetson AGX Orin Developer Kit.")
        setup = (RESOURCE_DIRECTORY / "scripts/orin/agx_setup_can.sh").read_text(encoding="utf-8")
        command.extend(
            [
                host,
                "python3",
                "-c",
                shlex.quote(CAN_START_SCRIPT),
                "password" if password_auth else "key",
                shlex.quote(setup),
            ]
        )
        return command
    if action == "install":
        if not re.fullmatch(r"[a-f0-9]{64}", digest):
            raise ValueError("Invalid offline kit checksum.")
        command.extend([host, "python3", "-c", shlex.quote(ORIN_INSTALL_SCRIPT), digest])
        return command
    if action in {"status", "feedback", "demo", "bench"}:
        # Stay below CreateProcessW's command limit with the full offline kit.
        # Base85 includes shell metacharacters, so quote the entire remote argument.
        kit = shlex.quote(base64.b85encode(bundle_bytes()).decode("ascii"))
        command.extend([
            host, "python3", "-c", shlex.quote(ORIN_POSE_SCRIPT), kit,
            action, "--interface", interface,
        ])
        if axes:
            command.extend(["--axes", *axes])
        return command
    command.extend(
        [
            host,
            "python3",
            "~/aurora-orin/robot_link.py",
            action,
            "--interface",
            interface,
        ]
    )
    if action == "elbow":
        command.extend(["--count", str(count)])
    if action == "bench" and axes:
        command.extend(["--axes", *axes])
    return command


def add_live_arguments(parser):
    """Common desktop options. Each tool validates its own live prerequisites."""
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--host", default="")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)


class RemoteBench:
    def __init__(self, host, channel, axes, *, password=None, action="bench"):
        self.events = SimpleQueue()
        command = orin_command(host, action, channel, axes=axes, password_auth=password is not None)
        self.memory = JointMemory(host, channel, (*axes, *SERVO_AXES) if action == "demo" else axes)
        self.taught = load_profile(host, channel)
        self.memory.data["limits"] = self.taught.copy()
        self.prompt = PasswordPrompt(password) if password is not None else None
        try:
            self.process = subprocess.Popen(
                command,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                env=self.prompt.open() if self.prompt else None,
            )
        except BaseException:
            if self.prompt is not None:
                self.prompt.close()
            raise
        self.next_heartbeat = 0.0
        self.closed = False
        self.readers = [
            Thread(target=self._read, args=(self.process.stdout, True), daemon=True),
            Thread(target=self._read, args=(self.process.stderr, False), daemon=True),
        ]
        for reader in self.readers:
            reader.start()

    def _read(self, stream, structured):
        for line in stream:
            if structured:
                try:
                    event = json.loads(line)
                    if isinstance(event, dict) and "event" in event:
                        self.events.put((time.monotonic(), event))
                        continue
                except ValueError:
                    pass
            self.events.put((time.monotonic(), {"event": "log", "message": line.strip()}))

    def send(self, operation, **fields):
        if self.closed:
            raise OSError("Orin connection closed.")
        if operation == "enable_motion":
            if fields.pop("reference_confirmed", False) is not True:
                raise OSError("Confirm the physical reference before enabling motion.")
            self.memory.confirm(time.monotonic())
        confirmed = self.memory.confirmed
        self.memory.command(operation, fields)
        try:
            self.process.stdin.write(json.dumps({"op": operation, **fields}, allow_nan=False) + "\n")
            self.process.stdin.flush()
            if operation == "stop" and confirmed and not self.memory.confirmed:
                self.send("disable_motion")
        except OSError:
            self.memory.invalidate("Connection lost during command.")
            raise

    def drain(self, *, child_exited=False):
        confirmed = self.memory.confirmed
        if child_exited:
            # Keep the final structured fault before reporting a generic SSH disconnect.
            self.readers[0].join(timeout=0.1)
        for _ in range(100):
            try:
                stamp, event = self.events.get_nowait()
            except Empty:
                break
            self.memory.observe(event, stamp)
            if not event.get("passive") and event["event"] != "encoder_sample":
                yield event
        if child_exited:
            self.memory.invalidate("Orin connection closed unexpectedly.")
        self.memory.flush(time.monotonic())
        if (confirmed and not self.memory.confirmed and self.memory.status == "Unknown"
                and not self.closed and not child_exited):
            self.send("disable_motion")

    def heartbeat(self):
        now = time.monotonic()
        if now >= self.next_heartbeat:
            self.send("heartbeat")
            self.next_heartbeat = now + 0.3

    def shutdown(self, *, timeout=0.5):
        if self.closed:
            return self.process.poll() == 0
        with contextlib.suppress(OSError):
            self.send("close")
        self.closed = True
        with contextlib.suppress(OSError):
            self.process.stdin.close()
        try:
            self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        for reader in self.readers:
            reader.join()
        # Account for the last reports even when the GUI has stopped polling.
        while not self.events.empty():
            stamp, event = self.events.get_nowait()
            self.memory.observe(event, stamp)
        self.memory.close(self.process.returncode == 0)
        self.process.stdout.close()
        self.process.stderr.close()
        if self.prompt:
            self.prompt.close()
        return self.process.returncode == 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action", choices=("status", "feedback", "elbow", "restart", "start", "install")
    )
    parser.add_argument("--host", default="")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--axes", nargs="+", choices=tuple(AXES), default=[])
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if (
        args.password_stdin or args.action in {"feedback", "restart", "start", "install"}
    ) and not args.host:
        parser.error("Choose an Orin SSH host.")
    process = None
    prompt = None
    try:
        password = read_password() if args.password_stdin else None
        bundle = bundle_bytes() if args.action == "install" else None
        enable_ctrl_break_as_interrupt(stdin_stop=True)
        if args.host:
            command = orin_command(
                args.host,
                args.action,
                args.interface,
                count=args.count,
                axes=args.axes,
                password_auth=args.password_stdin,
                digest=hashlib.sha256(bundle).hexdigest() if bundle is not None else "",
            )
            if password is not None:
                prompt = PasswordPrompt(password)
        elif sys.platform.startswith("linux"):
            script = RESOURCE_DIRECTORY / "scripts/orin/test_elbow_can.py"
            mode = "--status" if args.action == "status" else "--no-setup"
            command = [
                sys.executable,
                str(script),
                mode,
                "--interface",
                args.interface,
                "--count",
                str(args.count),
            ]
        else:
            raise ValueError("Set the Orin SSH host in Robot before checking physical CAN.")
        remote_input = bundle
        if password and args.action in {"restart", "start"}:
            remote_input = password.encode("utf-8") + b"\n"
        capture_status = args.action in {"status", "feedback"}
        process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE
            if remote_input is not None
            else subprocess.DEVNULL,
            env=prompt.open() if prompt else None,
            **(
                {
                    "stdout": subprocess.PIPE,
                    "stderr": subprocess.STDOUT,
                    "encoding": "utf-8",
                    "errors": "replace",
                }
                if capture_status
                else {}
            ),
        )
        if capture_status:
            missing = False
            with process.stdout:
                for line in process.stdout:
                    print(line.rstrip(), flush=True)
                    missing |= f"Cannot read {args.interface}:" in line and "does not exist" in line
            if missing:
                print(
                    "In Robot, use Start CAN to load and configure CAN0, then check feedback.",
                    flush=True,
                )
            return process.wait()
        if remote_input is not None:
            process.communicate(remote_input)
            return process.returncode
        return process.wait()
    except KeyboardInterrupt:
        if process is not None:
            process.terminate()
            process.wait()
        return 130
    except (OSError, ValueError) as error:
        print(f"Orin connection: {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        if prompt:
            prompt.close()


if __name__ == "__main__":
    raise SystemExit(main())
