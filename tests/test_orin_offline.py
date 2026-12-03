"""Verify the offline kit and bench limits without opening a CAN socket."""

import ast
import hashlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
from zipfile import ZipFile

from aurora.gui.project_tabs import ProjectTabsMixin
from aurora.gui.tool_catalog import arguments_for
from aurora.robot.can_protocol import jog_target
from aurora.robot.orin_bundle import build_bundle, bundle_bytes
from aurora.robot.orin_connection import (
    CAN_RESTART_SCRIPT,
    CAN_START_SCRIPT,
    ORIN_INSTALL_SCRIPT,
    orin_command,
)


class OrinOfflineTests(unittest.TestCase):
    def test_start_passes_password_only_on_stdin_and_reports_can0(self):
        setup = "project setup body"
        with (
            patch("sys.argv", ["start", "password", setup]),
            patch("sys.stdin", SimpleNamespace(buffer=io.BytesIO(b"example only\n"))),
            patch("signal.SIGHUP", 1, create=True),
            patch("signal.signal"),
            patch("shutil.which", return_value="/usr/bin/sudo"),
            patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as run,
        ):
            exec(CAN_START_SCRIPT, {})
        self.assertEqual(
            run.call_args_list[0].args[0],
            ["/usr/bin/sudo", "-S", "-p", "", "sh", "-c", setup, "aurora-can", "can0"],
        )
        self.assertEqual(run.call_args_list[0].kwargs["input"], b"example only\n")
        self.assertEqual(run.call_args_list[1].args[0][-1], "can0")
        with self.assertRaisesRegex(ValueError, "CAN0"):
            orin_command("robot@orin", "start", "can1")

    def test_install_verifies_bundle_and_preserves_unrelated_files(self):
        payload = bundle_bytes()
        with tempfile.TemporaryDirectory() as temporary:
            home = Path(temporary)
            kit = home / "aurora-orin"
            kit.mkdir()
            (kit / "keep.txt").write_text("keep", encoding="utf-8")
            with (
                patch.object(Path, "home", return_value=home),
                patch("sys.argv", ["install", hashlib.sha256(payload).hexdigest()]),
                patch("sys.stdin", SimpleNamespace(buffer=io.BytesIO(payload))),
            ):
                exec(ORIN_INSTALL_SCRIPT, {})
            self.assertTrue((kit / "robot_link.py").is_file())
            self.assertNotIn(b"\r\n", (kit / "agx_setup_can.sh").read_bytes())
            self.assertEqual((kit / "keep.txt").read_text(encoding="utf-8"), "keep")

    def test_robot_tab_uses_only_the_three_connected_bench_axes(self):
        panel = SimpleNamespace(_run_robot_tool=Mock())
        ProjectTabsMixin._open_live_robot_panel(panel)
        self.assertEqual(
            panel._run_robot_tool.call_args.kwargs["verified"], ("elbow", "updown", "upper")
        )

    def test_jog_clamps_to_the_existing_bench_range(self):
        self.assertEqual(jog_target(0.5, 1), 1.5)
        self.assertEqual(jog_target(0.5, -1), -0.5)
        self.assertEqual(jog_target(9.5, 1), 10)
        with self.assertRaisesRegex(ValueError, "bench limit"):
            jog_target(-10, -1)

    def test_restart_rejects_non_can_links_before_using_sudo(self):
        with (
            patch("sys.argv", ["restart", "eth0", "key"]),
            patch("shutil.which", side_effect=lambda path: path),
            patch("subprocess.check_output", return_value=b'[{"link_type":"ether"}]'),
            patch("subprocess.run") as run,
            self.assertRaisesRegex(SystemExit, "Choose a CAN interface"),
        ):
            exec(CAN_RESTART_SCRIPT, {})
        run.assert_not_called()

    def test_restart_keeps_settings_and_passes_sudo_password_on_stdin(self):
        input_pipe = SimpleNamespace(buffer=io.BytesIO(b"example only\n"))
        with (
            patch("sys.argv", ["restart", "can0", "password"]),
            patch("sys.stdin", input_pipe),
            patch("signal.SIGHUP", 1, create=True),
            patch("signal.signal"),
            patch("shutil.which", side_effect=lambda path: f"/sbin/{path}"),
            patch(
                "subprocess.check_output",
                side_effect=[
                    json.dumps([{"link_type": "can"}]).encode(),
                    " backlog 40b 2p requeues 7",
                    b'[{"flags":["NOARP"]}]',
                    b'[{"flags":["NOARP","UP"]}]',
                    " backlog 0b 0p requeues 7",
                ],
            ),
            patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as run,
            patch("builtins.print") as show,
        ):
            exec(CAN_RESTART_SCRIPT, {})
        actions = run.call_args_list
        self.assertEqual(len(actions), 3)
        for action, state in zip(actions[:2], ("down", "up"), strict=True):
            self.assertEqual(
                action.args[0],
                ["/sbin/sudo", "-S", "-p", "", "/sbin/ip", "link", "set", "dev", "can0", state],
            )
            self.assertEqual(action.kwargs["input"], b"example only\n")
        self.assertEqual(
            actions[-1].args[0], ["/sbin/ip", "-d", "-s", "link", "show", "dev", "can0"]
        )
        self.assertEqual(
            [call.args[0] for call in show.call_args_list],
            [
                "Linux TX queue before restart: 2 pending packet(s)",
                "can0 after down: DOWN",
                "can0 after up: UP",
                "Linux TX queue after restart: empty (0 pending packets)",
            ],
        )

    def test_robot_form_requires_an_orin_for_physical_actions(self):
        self.assertNotIn("--live", arguments_for("motor_test", {}))
        with self.assertRaisesRegex(ValueError, "SSH host"):
            arguments_for("elbow_can", {})
        with self.assertRaisesRegex(ValueError, "SSH host"):
            arguments_for("robot_can_feedback", {})
        with self.assertRaisesRegex(ValueError, "verified bench axis"):
            arguments_for("motor_test", {"host": "robot@orin", "live": True})
        args = arguments_for(
            "motor_test", {"host": "robot@orin", "live": True, "verified": "elbow"}
        )
        self.assertIn("--live", args)
        self.assertEqual(args[args.index("--verified") + 1], "elbow")
        for invalid in ("-oProxyCommand", "orin;whoami", "orin options"):
            with self.subTest(host=invalid), self.assertRaisesRegex(ValueError, "SSH alias"):
                orin_command(invalid, "elbow", "can0")

    def test_passive_feedback_action_uses_orin(self):
        args = arguments_for("robot_can_feedback", {"host": "robot@orin"})
        self.assertEqual(args, ["feedback", "--host", "robot@orin", "--interface", "can0"])
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            command = orin_command("robot@orin", "feedback", "can0")
        self.assertEqual(command[-3:], ["feedback", "--interface", "can0"])
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            selected = orin_command("robot@orin", "feedback", "can0", axes=("elbow", "updown"))
        self.assertEqual(selected[-3:], ["--axes", "elbow", "updown"])

    def test_direct_panel_uses_manual_zero_with_estimated_feedback(self):
        settings = {
            "host": "robot@orin", "live": True, "manual_zero": True,
            "verified": ["elbow", "updown"],
        }
        self.assertIn("--manual-zero", arguments_for("motor_test", settings))
        with self.assertRaisesRegex(ValueError, "estimated live feedback"):
            arguments_for("motor_test", {**settings, "feedback": "measured"})

    def test_one_live_panel_can_enable_all_four_verified_axes(self):
        axes = ["elbow", "updown", "leftright", "upper"]
        args = arguments_for("motor_test", {"host": "robot@orin", "live": True, "verified": axes})
        start = args.index("--verified") + 1
        self.assertEqual(args[start : start + len(axes)], axes)
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            command = orin_command("robot@orin", "bench", "can0", axes=axes)
        self.assertEqual(command[command.index("--axes") + 1 :], axes)

    def test_export_is_standalone_and_stops_when_desktop_goes_away(self):
        with tempfile.TemporaryDirectory() as temporary:
            target = Path(temporary)
            output = target / "AURORA-Orin-Offline.zip"
            build_bundle(output)
            with self.assertRaises(FileExistsError):
                build_bundle(output)
            with ZipFile(output) as package:
                self.assertEqual(
                    set(package.namelist()),
                    {
                        "README.txt",
                        "agx_setup_can.sh",
                        "can_protocol.py",
                        "robot_link.py",
                        "test_elbow_can.py",
                    },
                )
                for name in package.namelist():
                    if name.endswith(".py"):
                        ast.parse(package.read(name), filename=name, feature_version=(3, 8))
                package.extractall(target)
            script = """
import errno
import io
import struct
from contextlib import redirect_stdout
from unittest.mock import Mock, patch
from robot_link import BITRATE, Bench, FRAME, bind_feedback_socket, socket, watch_feedback

bus = Mock()
with (
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_FILTER", 1, create=True),
    patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
):
    bind_feedback_socket(bus, "can0", ["elbow", "updown"])
assert bus.setsockopt.call_args_list[0].args == (
    101, 1, struct.pack("=IIII", 0x4A0, 0xC00007FF, 0x4A2, 0xC00007FF)
)
assert bus.setsockopt.call_args_list[1].args == (101, 2, struct.pack("=I", 0x40))
bus.bind.assert_called_once_with(("can0",))

listener = Mock()
listener.__enter__ = Mock(return_value=listener)
listener.__exit__ = Mock()
listener.recv.return_value = FRAME.pack(0x4A2, 4, struct.pack("<f", 0))
status = ("ERROR-ACTIVE", BITRATE, set(), {"bus-errors": 0}, (0, 0))
with (
    patch("robot_link.socket.socket", return_value=listener, create=True),
    patch.object(socket, "AF_CAN", 29, create=True),
    patch.object(socket, "CAN_RAW", 1, create=True),
    patch("robot_link.bind_feedback_socket"),
    patch("robot_link.link_status", return_value=status),
    patch("robot_link.monotonic", side_effect=[0, 0.1, 3.1]),
    redirect_stdout(io.StringIO()) as output,
):
    assert watch_feedback("can0", ["elbow", "updown"]) == 0
assert "0x4A2): 1 frame" in output.getvalue()
assert "0x4A0): no valid angle frames" in output.getvalue()
listener.send.assert_not_called()

commands = []
events = []
bench = Bench(["elbow"], lambda ident, data: commands.append((ident, data)),
              lambda event, **fields: events.append(event), now=1)
request = {"op": "move", "axis": "elbow", "target": 3, "speed": 1}
try:
    bench.command(request, 1)
except ValueError:
    pass
else:
    raise AssertionError("Moved without feedback")
assert not commands
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 0)), 1.1)
assert bench.command(request, 1.1)
assert commands[-1][0] == 0x240
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 0)), 2.4)
assert not bench.tick(2.5)
bench.stop_active()
assert commands[-1] == (0x140, b"")
assert not bench.command({"op": "heartbeat"}, 3)
bench = Bench(["elbow"], lambda ident, data: commands.append((ident, data)),
              lambda event, **fields: events.append(event), now=3)
assert bench.command({"op": "heartbeat"}, 3)
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 0)), 3.1)
assert bench.command(request, 3.1)
assert bench.command({"op": "heartbeat"}, 4.4)
assert bench.tick(4.7)
assert events[-1] == "stopped"
assert commands[-1] == (0x140, b"")
assert bench.command({"op": "heartbeat"}, 5)
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 0)), 5)
assert bench.command({**request, "target": 1}, 5)
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 1)), 5.2)
bench.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", 1)), 5.4)
assert events[-1] == "reached"
assert not bench.active
# A reached target does not send an explicit STOP or latch older firmware.
assert commands[-1] == (0x240, struct.pack("<ff", 1, 1))
assert bench.command({**request, "target": 0}, 5.4)
assert commands[-1] == (0x240, struct.pack("<ff", 0, 1))

bus_off = FRAME.pack(0x20000040, 8, b"")
try:
    bench.receive(bus_off, 5.5)
except RuntimeError as error:
    assert "BUS-OFF" in str(error)
else:
    raise AssertionError("Bus-off did not end the session")

bench.transmit = Mock(side_effect=[OSError(errno.ENOBUFS, "queue full"), None])
with patch("robot_link.sleep"):
    bench.stop_active()
assert [call.args for call in bench.transmit.call_args_list] == [(0x140, b""), (0x140, b"")]
assert not bench.active
"""
            result = subprocess.run(
                [sys.executable, "-S", "-c", script],
                cwd=target,
                env={**os.environ, "PYTHONPATH": "", "PYTHONDONTWRITEBYTECODE": "1"},
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
