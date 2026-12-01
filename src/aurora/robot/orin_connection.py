# Majd, Christian
"""Connect the desktop CAN controls to the offline kit on Orin."""

import argparse
import contextlib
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
from aurora.robot.can_protocol import AXES
from aurora.robot.ssh_password import PasswordPrompt, read_password

CAN_RESTART_SCRIPT = """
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
# Finish the down/up pair even if the desktop closes its SSH connection.
for name in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
    signal.signal(name, signal.SIG_IGN)
observations = []
for state in ("down", "up"):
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
subprocess.run([ip, "-d", "-s", "link", "show", "dev", interface], check=True, timeout=3)
report_queue("after")
if observations != ["DOWN", "UP"]:
    sys.exit("The down/up transition could not be verified.")
"""


def validate_orin_host(host, *, password_auth=False):
    if not re.fullmatch(r"(?:[A-Za-z0-9_][A-Za-z0-9_.-]*@)?[A-Za-z0-9][A-Za-z0-9_.-]*", host):
        raise ValueError("Enter the Orin SSH alias or user@hostname/IP from your local network.")
    if password_auth and "@" not in host:
        raise ValueError(
            "Enter the Orin username and address as user@host when signing in with a password."
        )


def orin_command(host, action, interface, *, count=10, axes=(), password_auth=False):
    validate_orin_host(host, password_auth=password_auth)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}", interface):
        raise ValueError("Enter a valid CAN interface, for example can0.")
    if action not in {"status", "feedback", "elbow", "bench", "restart"} or not 1 <= count <= 100:
        raise ValueError("Invalid Orin action or probe count.")
    if action == "bench" and (not axes or set(axes) - AXES.keys()):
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
    if action == "bench":
        command.extend(["--axes", *axes])
    return command


class RemoteBench:
    def __init__(self, host, channel, axes, *, password=None):
        self.events = SimpleQueue()
        command = orin_command(
            host, "bench", channel, axes=axes, password_auth=password is not None
        )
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
                        self.events.put(event)
                        continue
                except ValueError:
                    pass
            self.events.put({"event": "log", "message": line.strip()})

    def send(self, operation, **fields):
        if self.closed:
            raise OSError("Orin connection closed.")
        self.process.stdin.write(json.dumps({"op": operation, **fields}, allow_nan=False) + "\n")
        self.process.stdin.flush()

    def drain(self, *, child_exited=False):
        if child_exited:
            # Keep the final structured fault before reporting a generic SSH disconnect.
            self.readers[0].join(timeout=0.1)
        for _ in range(100):
            try:
                yield self.events.get_nowait()
            except Empty:
                return

    def heartbeat(self):
        now = time.monotonic()
        if now >= self.next_heartbeat:
            self.send("heartbeat")
            self.next_heartbeat = now + 0.3

    def shutdown(self):
        if self.closed:
            return
        with contextlib.suppress(OSError):
            self.send("close")
        self.closed = True
        with contextlib.suppress(OSError):
            self.process.stdin.close()
        try:
            self.process.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        for reader in self.readers:
            reader.join()
        self.process.stdout.close()
        self.process.stderr.close()
        if self.prompt:
            self.prompt.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "feedback", "elbow", "restart"))
    parser.add_argument("--host", default="")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if (args.password_stdin or args.action in {"feedback", "restart"}) and not args.host:
        parser.error("Choose an Orin SSH host.")
    process = None
    prompt = None
    try:
        password = read_password() if args.password_stdin else None
        enable_ctrl_break_as_interrupt(stdin_stop=True)
        if args.host:
            command = orin_command(
                args.host,
                args.action,
                args.interface,
                count=args.count,
                password_auth=args.password_stdin,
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
        sudo_input = (
            password.encode("utf-8") + b"\n" if password and args.action == "restart" else None
        )
        process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE if sudo_input is not None else subprocess.DEVNULL,
            env=prompt.open() if prompt else None,
        )
        if sudo_input is not None:
            process.communicate(sudo_input)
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
