# Majd, Christian
"""Pass one password to OpenSSH without putting it in files, arguments, or logs."""

import json
import os
import secrets
import socket
import sys
import tempfile
import time
from pathlib import Path
from threading import Event, Thread


def read_password():
    # Read just the credential message. The normal worker owns subsequent stop commands.
    line = bytearray()
    while len(line) < 8192:
        byte = os.read(sys.stdin.fileno(), 1)
        if byte == b"\n":
            break
        if not byte:
            raise ValueError("The desktop did not send an SSH password.")
        line.extend(byte)
    else:
        raise ValueError("The SSH password message is too long.")
    try:
        password = json.loads(line)["password"]
    except (ValueError, KeyError, TypeError) as error:
        raise ValueError("The desktop sent an invalid SSH password message.") from error
    if (
        not isinstance(password, str)
        or not password
        or any(char in password for char in "\x00\r\n")
    ):
        raise ValueError("Enter a single-line SSH password.")
    return password


def serve_prompt(listener, token, password, closed):
    deadline = time.monotonic() + 15
    while not closed.is_set() and time.monotonic() < deadline:
        try:
            connection, _ = listener.accept()
        except TimeoutError:
            continue
        except OSError:
            return
        with connection:
            connection.settimeout(0.5)
            try:
                # The random token limits this one-use listener to our helper process.
                with connection.makefile("rb") as stream:
                    if not secrets.compare_digest(stream.readline(128), token):
                        continue
                connection.sendall(password)
            except OSError:
                return
        return


class PasswordPrompt:
    def __init__(self, password):
        self.password = password.encode("utf-8")
        self.closed = Event()
        self.listener = None
        self.directory = None
        self.thread = None

    def open(self):
        try:
            self.directory = tempfile.TemporaryDirectory(prefix="aurora-ssh-")
            directory = Path(self.directory.name)
            if os.name == "nt":
                launcher = directory / "askpass.cmd"
                launcher.write_text(
                    '@echo off\n"%AURORA_ASKPASS_PYTHON%" -I -S "%AURORA_ASKPASS_SCRIPT%"\n',
                    encoding="ascii",
                )
            else:
                launcher = directory / "askpass"
                launcher.write_text(
                    '#!/bin/sh\nexec "$AURORA_ASKPASS_PYTHON" -I -S "$AURORA_ASKPASS_SCRIPT"\n',
                    encoding="ascii",
                )
                launcher.chmod(0o700)
            self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.listener.bind(("127.0.0.1", 0))
            self.listener.listen(1)
            self.listener.settimeout(0.2)
            address = self.listener.getsockname()
            token = secrets.token_urlsafe(32)
            self.thread = Thread(
                target=serve_prompt,
                args=(self.listener, token.encode("ascii") + b"\n", self.password, self.closed),
                daemon=True,
            )
            self.thread.start()
            self.password = b""
            return {
                **os.environ,
                "SSH_ASKPASS": str(launcher),
                "SSH_ASKPASS_REQUIRE": "force",
                "AURORA_ASKPASS_PORT": str(address[1]),
                "AURORA_ASKPASS_TOKEN": token,
                "AURORA_ASKPASS_PYTHON": sys.executable,
                "AURORA_ASKPASS_SCRIPT": str(Path(__file__).resolve()),
            }
        except BaseException:
            self.close()
            raise

    def close(self):
        self.closed.set()
        if self.thread is not None and self.thread.is_alive():
            self.thread.join()
        if self.listener is not None:
            self.listener.close()
        if self.directory is not None:
            self.directory.cleanup()


if __name__ == "__main__":
    with socket.create_connection(("127.0.0.1", int(os.environ["AURORA_ASKPASS_PORT"])), 2) as link:
        link.sendall(os.environ["AURORA_ASKPASS_TOKEN"].encode("ascii") + b"\n")
        with link.makefile("rb") as incoming:
            value = incoming.read(4096)
    if not value:
        raise SystemExit(1)
    sys.stdout.buffer.write(value + b"\n")
