# Majd
"""Verify the offline kit and bench limits without opening a CAN socket."""

import ast
import base64
import hashlib
import io
import json
import os
import shlex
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
from aurora.robot.can_protocol import jog_target, joint_limits
from aurora.robot.orin_bundle import build_bundle, bundle_bytes
from aurora.robot.orin_connection import (
    CAN_RESTART_SCRIPT,
    CAN_START_SCRIPT,
    ORIN_INSTALL_SCRIPT,
    ORIN_POSE_SCRIPT,
    orin_command,
)
from aurora.robot.serial_monitor import main as serial_monitor


class OrinOfflineTests(unittest.TestCase):
    def test_robot_serial_monitor_leaves_control_lines_low_when_opening(self):
        serial_port = Mock()
        serial_port.__enter__ = Mock(return_value=serial_port)
        serial_port.__exit__ = Mock()
        serial_port.open.side_effect = lambda: self.assertEqual(
            (serial_port.port, serial_port.dtr, serial_port.rts), ("COM7", False, False)
        )
        serial = SimpleNamespace(Serial=Mock(return_value=serial_port))
        with (
            patch.dict(sys.modules, {"serial": serial}),
            patch("aurora.robot.serial_monitor._list_ports", return_value=[]),
            patch("aurora.robot.serial_monitor.enable_ctrl_break_as_interrupt") as stop,
        ):

            def read_line(**_):
                stop.call_args.kwargs["on_stop"]()
                return b"\x1b[32mTWAI TX success\x1b[0m\r\n"

            serial_port.read_until.side_effect = read_line
            with patch("builtins.print") as output:
                self.assertEqual(serial_monitor(["--port", "COM7"]), 0)
            output.assert_any_call("TWAI TX success", flush=True)
        serial_port.open.assert_called_once()

    def test_serial_monitor_follows_the_same_device_to_a_new_com_port(self):
        usb = dict(vid=0x303A, pid=0x1001, location=None)
        original = SimpleNamespace(device="COM9", serial_number="hand", **usb)
        other = SimpleNamespace(device="COM9", serial_number="other", **usb)
        returned = SimpleNamespace(device="COM10", serial_number="hand", **usb)
        old_port, new_port = Mock(), Mock()
        for port in (old_port, new_port):
            port.__enter__ = Mock(return_value=port)
            port.__exit__ = Mock(return_value=False)
        old_port.read_until.side_effect = PermissionError(13, "ClearCommError failed")
        serial = SimpleNamespace(Serial=Mock(side_effect=[old_port, new_port]))
        with (
            patch.dict(sys.modules, {"serial": serial}),
            patch("aurora.robot.serial_monitor._list_ports", side_effect=[
                [original], [other], [other, returned],
            ]),
            patch("aurora.robot.serial_monitor.RECONNECT_INTERVAL", 0),
            patch("aurora.robot.serial_monitor.enable_ctrl_break_as_interrupt") as stop,
            patch("builtins.print") as output,
        ):
            def read_boot(**_):
                stop.call_args.kwargs["on_stop"]()
                return b"Project name: robot_hand_motor_module\r\n"

            new_port.read_until.side_effect = read_boot
            self.assertEqual(serial_monitor(["--port", "COM9"]), 0)
        old_port.__exit__.assert_called_once()
        self.assertEqual(old_port.port, "COM9")
        self.assertEqual((new_port.port, new_port.dtr, new_port.rts), ("COM10", False, False))
        output.assert_any_call("Reconnected on COM10 at 115200 baud.", flush=True)
        output.assert_any_call("Project name: robot_hand_motor_module", flush=True)

    def test_start_passes_password_only_on_stdin_and_reports_can0(self):
        setup = "project setup body"
        with (
            patch("sys.argv", ["start", "password", setup]),
            patch("sys.stdin", SimpleNamespace(buffer=io.BytesIO(b"example only\n"))),
            patch("signal.SIGHUP", 1, create=True),
            patch("signal.signal"),
            patch("shutil.which", return_value="/usr/bin/sudo"),
            patch("subprocess.check_output", return_value="can state ERROR-ACTIVE") as report,
            patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as run,
        ):
            exec(CAN_START_SCRIPT, {})
        self.assertEqual(
            run.call_args_list[0].args[0],
            ["/usr/bin/sudo", "-S", "-p", "", "sh", "-c", setup, "aurora-can", "can0"],
        )
        self.assertEqual(run.call_args_list[0].kwargs["input"], b"example only\n")
        self.assertEqual(report.call_args.args[0][-1], "can0")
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

    def test_live_panel_offers_arm_wrist_and_fingers(self):
        panel = SimpleNamespace(_run_robot_tool=Mock())
        ProjectTabsMixin._open_live_robot_panel(panel)
        self.assertEqual(
            panel._run_robot_tool.call_args.kwargs["verified"],
            ("elbow", "updown", "leftright", "upper", "wrist", "thumb", "index", "middle", "ring", "pinky"),
        )

    def test_travel_above_per_axis_limits_preserves_control(self):
        self.assertEqual(joint_limits("elbow", 100, 1), (90, 1))
        self.assertEqual(joint_limits("updown", 100, 1), (60, 1))
        self.assertEqual(jog_target(0.0, 1, step=0.25), 0.25)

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
                    "can <BERR-REPORTING> state ERROR-ACTIVE",
                ],
            ),
            patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as run,
            patch("builtins.print") as show,
        ):
            exec(CAN_RESTART_SCRIPT, {})
        actions = run.call_args_list
        self.assertEqual(len(actions), 2)
        for action, state in zip(actions, ("down", "up"), strict=True):
            self.assertEqual(
                action.args[0],
                ["/sbin/sudo", "-S", "-p", "", "/sbin/ip", "link", "set", "dev", "can0", state],
            )
            self.assertEqual(action.kwargs["input"], b"example only\n")
        self.assertEqual(
            [call.args[0] for call in show.call_args_list],
            [
                "Linux TX queue before restart: 2 pending packet(s)",
                "+ sudo ip link set dev can0 down",
                "+ sudo ip link set dev can0 up",
                "can0 after down: DOWN",
                "can0 after up: UP",
                "Linux TX queue after restart: empty (0 pending packets)",
                "can <BERR-REPORTING> state ERROR-ACTIVE",
                "can0: ERROR-ACTIVE. Check CAN feedback to confirm the ESP32s are sending.",
            ],
        )

    def test_can0_restart_uses_the_driver_reload_setup(self):
        setup = "project reload setup body"
        with (
            patch("sys.argv", ["restart", "can0", "key", setup]),
            patch("signal.SIGHUP", 1, create=True),
            patch("signal.signal"),
            patch("shutil.which", side_effect=lambda path: path),
            patch(
                "subprocess.check_output",
                side_effect=[b'[{"link_type":"can"}]', "backlog 0b 0p", "backlog 0b 0p",
                             "can state ERROR-ACTIVE"],
            ),
            patch("subprocess.run", return_value=SimpleNamespace(returncode=0)) as run,
            self.assertRaises(SystemExit) as result,
        ):
            exec(CAN_RESTART_SCRIPT, {})
        self.assertEqual(result.exception.code, 0)
        self.assertEqual(run.call_args.args[0],
                         ["sudo", "-n", "sh", "-c", setup, "aurora-can", "can0", "reload"])
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            command = orin_command("robot@orin", "restart", "can0")
        self.assertIn("modprobe -r mttcan", shlex.split(command[-1])[0])

    def test_link_up_cannot_report_success_when_controller_is_error_passive(self):
        helpers, _ = CAN_RESTART_SCRIPT.split('interface = sys.argv[1]', 1)
        scope = {}
        exec(helpers, scope)
        with (
            patch("subprocess.check_output", return_value="can state ERROR-PASSIVE"),
            patch("builtins.print"),
            self.assertRaisesRegex(SystemExit, "can0 remains ERROR-PASSIVE"),
        ):
            scope["report_can_state"]("ip", "can0")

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
        self.assertEqual(shlex.split(command[-5]), [ORIN_POSE_SCRIPT])
        self.assertEqual(base64.b85decode(shlex.split(command[-4])[0]), bundle_bytes())
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            selected = orin_command("robot@orin", "feedback", "can0", axes=("elbow", "updown"))
        self.assertEqual(selected[-3:], ["--axes", "elbow", "updown"])

    def test_direct_panel_uses_manual_zero_with_estimated_feedback(self):
        settings = {
            "host": "robot@orin",
            "live": True,
            "manual_zero": True,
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

    def test_live_arm_and_hand_use_the_current_helper_over_ssh(self):
        axes = ("updown", "wrist", "thumb")
        with patch("aurora.robot.orin_connection.shutil.which", return_value="ssh"):
            command = orin_command("robot@orin", "bench", "can0", axes=axes)
        script, kit = command[-9:-7]
        self.assertEqual(shlex.split(script), [ORIN_POSE_SCRIPT])
        self.assertEqual(base64.b85decode(shlex.split(kit)[0]), bundle_bytes())
        self.assertEqual(command[-7:], ["bench", "--interface", "can0", "--axes", *axes])
        ast.parse(ORIN_POSE_SCRIPT, feature_version=(3, 8))

    def test_full_motor_panel_fits_windows_and_round_trips_remote_shell(self):
        from aurora.robot.can_protocol import MOTOR_AXES

        with patch("aurora.robot.orin_connection.shutil.which", return_value=r"C:\Windows\System32\OpenSSH\ssh.exe"):
            command = orin_command("robot@orin", "bench", "can0", axes=tuple(MOTOR_AXES), password_auth=True)
        invocation = subprocess.list2cmdline(command)
        self.assertLess(len(invocation.encode("utf-16-le")) // 2, 32767)
        remote = shlex.split(" ".join(command[command.index("python3"):]))
        self.assertEqual(remote[:3], ["python3", "-c", ORIN_POSE_SCRIPT])
        self.assertEqual(base64.b85decode(remote[3]), bundle_bytes())
        self.assertEqual(remote[4:], ["bench", "--interface", "can0", "--axes", *MOTOR_AXES])

    def test_gui_export_replaces_existing_zip_and_preserves_it_if_replace_fails(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "AURORA-Orin-Offline.zip"
            output.write_bytes(b"previous export")
            self.assertEqual(
                arguments_for("orin_bundle", {"output": str(output)}),
                ["--replace", "--output", str(output.absolute())],
            )
            with (
                patch.object(Path, "replace", side_effect=PermissionError("file is open")),
                self.assertRaises(PermissionError),
            ):
                build_bundle(output, replace=True)
            self.assertEqual(output.read_bytes(), b"previous export")
            self.assertEqual(list(output.parent.iterdir()), [output])
            build_bundle(output, replace=True)
            with ZipFile(output) as package:
                self.assertIsNone(package.testzip())
                self.assertIn("robot_link.py", package.namelist())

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
                        "demo_sequence.py",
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
from can_protocol import AXES, FINGER_POSES, BenchMotion, from_can_angle, to_can_angle
from demo_sequence import DEMO_AXES, STOP_ACK, build_sequence
from robot_link import BITRATE, Bench, DemoBench, FRAME, bind_feedback_socket, socket, watch_feedback

bus = Mock()
with (
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_FILTER", 1, create=True),
    patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
):
    bind_feedback_socket(bus, "can0", ["elbow", "updown"])
assert bus.setsockopt.call_args_list[0].args == (
    101, 1, struct.pack("=IIIIIIIIII", 0x4A0, 0xC00007FF, 0x4A2, 0xC00007FF,
                        0x4A9, 0xC00007FF, 0x4A6, 0xC00007FF, 0x4A5, 0xC00007FF)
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
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
    patch("robot_link.link_status", return_value=status),
    patch("robot_link.monotonic", side_effect=[0, 0.1, 0.15, 3.1]),
    redirect_stdout(io.StringIO()) as output,
):
    assert watch_feedback("can0", ["elbow", "updown"]) == 0
assert "0x4A2): 1 frame" in output.getvalue()
assert "0x4A0): no valid angle frames" in output.getvalue()
assert "1 data/remote frames, 0 error frames" in output.getvalue()
assert "0x4A2 DLC=4 count=1 first=00 00 00 00" in output.getvalue()
listener.send.assert_not_called()

for frame, expected in (
    (FRAME.pack(0x123, 8, bytes(8)), "CAN activity was seen"),
    (FRAME.pack(0x20000008, 8, bytes(8)), "error 0x008 (protocol) DLC=8 count=1"),
):
    listener.recv.return_value = frame
    with (
        patch("robot_link.socket.socket", return_value=listener, create=True),
        patch.object(socket, "AF_CAN", 29, create=True),
        patch.object(socket, "CAN_RAW", 1, create=True),
        patch.object(socket, "SOL_CAN_RAW", 101, create=True),
        patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
        patch("robot_link.link_status", return_value=status),
        patch("robot_link.monotonic", side_effect=[0, 0.1, 0.15, 3.1]),
        redirect_stdout(io.StringIO()) as output,
    ):
        assert watch_feedback("can0", ["updown"]) == 1
    assert expected in output.getvalue()
listener.send.assert_not_called()

listener.recv.side_effect = [
    FRAME.pack(0x4A2, 4, struct.pack("<f", 0)),
    FRAME.pack(0x4A6, 8, struct.pack("<if", 11, 250)),
    FRAME.pack(0x20000088, 8, bytes(8)),
]
with (
    patch("robot_link.socket.socket", return_value=listener, create=True),
    patch.object(socket, "AF_CAN", 29, create=True),
    patch.object(socket, "CAN_RAW", 1, create=True),
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
    patch("robot_link.link_status", side_effect=[status, ("ERROR-ACTIVE", BITRATE, set(), {"bus-errors": 1}, (0, 0))]),
    patch("robot_link.monotonic", side_effect=[0, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 3.1]),
    redirect_stdout(io.StringIO()) as output,
):
    assert watch_feedback("can0", ["updown", "leftright"]) == 2
assert "STEP count (0x4A6): 1 frames, last +11" in output.getvalue()
assert "STEP count (0x4A7): no reports" in output.getvalue()
assert "CAN warning: feedback received" in output.getvalue()
listener.send.assert_not_called()
listener.recv.side_effect = None

from robot_link import (CAN_EFF_FLAG, ConfirmedCanTransmitter, FINGER_STOP,
                        MotionSessionTransport, SERVO_JOG_ID, SERVO_PWM_ID)

session_tx = Mock()
session_events = []
session = MotionSessionTransport(session_tx, ["elbow", "wrist"], lambda event, **info: session_events.append(info))
try:
    session(0x240, b"")
except ValueError:
    pass
else:
    raise AssertionError("Motion allowed before explicit enable")
session_tx.assert_not_called()
for ident, token in ((0x4AB, 123), (0x4AC, 456)):
    session.observe(FRAME.pack(ident, 5, bytes((2, 0)) + token.to_bytes(3, "little")), 0)
session.enable(0.1)
assert not session.ready
for ident, token in ((0x4AB, 234), (0x4AC, 567)):
    session.observe(FRAME.pack(ident, 5, bytes((2, 2)) + token.to_bytes(3, "little")), 0.15)
assert not session.ready
session_tx.assert_called_with(0x27E, b"\x02" + (567).to_bytes(3, "little"))
for ident, token in ((0x4AB, 234), (0x4AC, 567)):
    session.observe(FRAME.pack(ident, 5, bytes((2, 1)) + token.to_bytes(3, "little")), 0.2)
assert session.ready
session(0x240, struct.pack("<ff", 1, 1))
session_tx.assert_called_with(CAN_EFF_FLAG | (234 << 5) | 3, struct.pack("<ff", 1, 1))
session.tick(0.31)
session_tx.assert_called_with(0x27E, b"\x02" + (567).to_bytes(3, "little"))
try:
    session.observe(FRAME.pack(0x4AB, 5, bytes((2, 0)) + (789).to_bytes(3, "little")), 0.4)
except RuntimeError:
    pass
else:
    raise AssertionError("No failure on ESP32 reboot")
assert not session.ready
session.disable()
assert not session.ready and not session.tokens
assert session_events[-1] == {"state": "disabled"}

listener.recv.return_value = FRAME.pack(SERVO_PWM_ID, 7, struct.pack("<BHHH", 2, 1700, 1100, 1900))
with (
    patch("robot_link.socket.socket", return_value=listener, create=True),
    patch.object(socket, "AF_CAN", 29, create=True),
    patch.object(socket, "CAN_RAW", 1, create=True),
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_ERR_FILTER", 2, create=True),
    patch("robot_link.link_status", return_value=status),
    patch("robot_link.monotonic", side_effect=[0, 0.1, 0.15, 3.1]),
    redirect_stdout(io.StringIO()) as output,
):
    assert watch_feedback("can0", ["updown"]) == 0
assert "Index finger PWM: 1 frames, last 1700 us" in output.getvalue()
assert "Wrist PWM: no valid report" in output.getvalue()
listener.send.assert_not_called()

elbow_events = []
elbow_tx = Mock()
latch = Bench(["elbow"], elbow_tx, lambda event, **info: elbow_events.append((event, info)), 1.0)
latch.receive(FRAME.pack(0x4A0, 4, struct.pack("<f", -90)), 1.1)
latch.receive(FRAME.pack(0x4A5, 1, b"\x01"), 1.1)
assert elbow_events[-1] == ("elbow_state", {"state": "STOP latched"})
try:
    latch.command({"op": "move", "axis": "elbow", "target": -89.0, "speed": 1.0, "travel": 90}, 1.2)
except ValueError as error:
    assert "STOP latched" in str(error)
else:
    raise AssertionError("Elbow command accepted while its STOP is latched")
elbow_tx.assert_not_called()
latch.receive(FRAME.pack(0x4A5, 5, struct.pack("<Bi", 3, -24000)), 1.2)
assert elbow_events[-1] == ("elbow_state", {"state": "Stopped", "steps": -24000})
latch.command({"op": "move", "axis": "elbow", "target": -89.0, "speed": 1.0, "travel": 90}, 1.3)
elbow_tx.assert_called_once_with(0x240, struct.pack("<ff", -89, 1))
step_events = []
step_bench = Bench(["updown", "leftright", "upper", "elbow"], Mock(),
                   lambda event, **info: step_events.append((event, info)), 0)
for ident, axis in ((0x4A6, "updown"), (0x4A7, "leftright"), (0x4A8, "upper"), (0x4A9, "elbow")):
    step_bench.receive(FRAME.pack(ident, 8, struct.pack("<if", -300, 250)), 0.1)
    assert step_events[-1] == ("joint_steps", {"axis": axis, "count": -300, "steps_per_degree": 250})
step_bench.receive(FRAME.pack(0x4A2, 4, struct.pack("<f", -1.2)), 0.1)
step_bench.command({"op": "move", "axis": "updown", "target": -299 / 250,
                    "target_steps": -299, "speed": 1}, 0.1)
for now in (0.2, 0.4):
    step_bench.receive(FRAME.pack(0x4A2, 4, struct.pack("<f", -1.2)), now)
assert "updown" in step_bench.active
step_bench.receive(FRAME.pack(0x4A6, 8, struct.pack("<if", -299, 250)), 0.5)
assert step_events[-1][0] == "reached"
assert "updown" not in step_bench.active

servo_events = []
servo_tx = Mock()
servo_bench = Bench(["wrist"], servo_tx, lambda event, **info: servo_events.append((event, info)), 1.0)
servo_bench.receive(FRAME.pack(SERVO_PWM_ID, 7, struct.pack("<BHHH", 0, 1498, 500, 2500)), 1.1)
assert servo_events == [("servo_pwm", {"axis": "wrist", "pulse": 1498, "lower": 500, "upper": 2500})]
servo_bench.command({"op": "servo_jog", "axis": "wrist", "direction": -1, "expanded": True}, 1.2)
servo_tx.assert_called_once_with(SERVO_JOG_ID, bytes((0, 0, 1)))

body = struct.pack("<ff", 1, 1)
frame = FRAME.pack(0x220, 8, body)
stop_frame = FRAME.pack(0x120, 0, b"")
tx_socket = Mock()
tx_socket.send.return_value = FRAME.size
with (
    patch.object(socket, "SOL_CAN_RAW", 101, create=True),
    patch.object(socket, "CAN_RAW_FILTER", 1, create=True),
    patch.object(socket, "CAN_RAW_RECV_OWN_MSGS", 4, create=True),
    patch.object(socket, "MSG_CONFIRM", 2048, create=True),
    patch("robot_link.select.select") as select,
    patch("robot_link.sleep"),
):
    tx = ConfirmedCanTransmitter(tx_socket, "can0", ["updown"])
    ready = ([tx_socket], [], [])
    empty = ([], [], [])
    select.side_effect = [ready, ready]
    tx_socket.recvmsg.side_effect = [(frame, [], 0, None), (frame, [], 2048, None)]
    tx(0x220, body)
    assert tx.pending is None
    assert tx_socket.send.call_count == 1

    select.side_effect = [empty, empty, ready, ready]
    tx_socket.recvmsg.side_effect = [(frame, [], 2048, None), (stop_frame, [], 2048, None)]
    for _ in range(2):
        try:
            tx(0x220, body)
        except TimeoutError:
            pass
        else:
            raise AssertionError("A frame with no TX confirmation did not block the next send")
    assert tx_socket.send.call_count == 2
    tx(0x120, b"")
    assert tx_socket.send.call_count == 3
    assert tx.pending is None

from robot_link import read_transmit_queue, require_transmit_progress
sample = " Sent 1792 bytes 112 pkt (dropped 74, overlimits 0 requeues 6)\\n backlog 176b 11p requeues 6"
with patch("robot_link.subprocess.check_output", return_value=sample):
    assert read_transmit_queue("can0") == (112, 74, 11)
with (
    patch("robot_link.read_transmit_queue", side_effect=[(112, 74, 11), (112, 74, 11)]),
    patch("robot_link.sleep"),
):
    try:
        require_transmit_progress("can0")
    except ValueError as error:
        assert "11 pending, 74 dropped" in str(error)
    else:
        raise AssertionError("A stalled transmit queue did not block a move")
with (
    patch("robot_link.read_transmit_queue", side_effect=[(112, 74, 1), (113, 74, 0)]),
    patch("robot_link.sleep"),
):
    require_transmit_progress("can0")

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

commands.clear()
bench = Bench(["updown", "wrist"], lambda ident, data: commands.append((ident, data)),
              lambda event, **fields: events.append(event), now=1)
bench.receive(FRAME.pack(0x4A2, 4, struct.pack("<f", 0)), 1)
pose = {"op": "pose", "targets": [
    {"axis": "updown", "target": 1, "speed": 1},
    {"axis": "wrist", "target": 141, "speed": 30},
]}
try:
    bench.command(pose, 1)
except ValueError:
    pass
else:
    raise AssertionError("Invalid coordinated target was accepted")
assert not commands
pose["targets"][1]["target"] = 20
with patch("robot_link.sleep"):
    assert bench.command(pose, 1)
assert commands == [(0x220, struct.pack("<ff", 1, 1)), (0x260, struct.pack("<ff", 20, 30))]
assert bench.command({"op": "heartbeat"}, 2.4)
assert bench.tick(2.6)
assert (0x120, b"") in commands and (0x160, b"") in commands

diagnostic = BenchMotion(9.9986, 10.9984, 0).timeout_reason(10.0)
assert "angle did not change" in diagnostic
assert "start 10.00°, last 10.00°, target 11.00° from boot" in diagnostic
assert "target not reached" in BenchMotion(0, -5, 0).timeout_reason(-3)

commands.clear()
hand = Bench(FINGER_POSES["open"], lambda ident, data: commands.append((ident, data)),
             lambda *args, **kwargs: None, now=0)
for now, pose in ((0, "open"), (0.25, "close")):
    with patch("robot_link.sleep"):
        assert hand.command({"op": "pose", "targets": [
            {"axis": key, "target": angle, "speed": 25}
            for key, angle in FINGER_POSES[pose].items()
        ]}, now)
assert [ident for ident, _ in commands] == list(range(0x261, 0x266)) * 2
assert [struct.unpack("<ff", data)[0] for _, data in commands] == [0] * 5 + [30, 85, 90, 50, 90]
hand.stop_active()
assert set(ident for ident, _ in commands[-5:]) == set(range(0x162, 0x167))
commands.clear()
hand.servo_deadlines = {axis: 1.0 for axis in FINGER_POSES["open"]}
assert hand.tick(1.0)
assert commands == [(FINGER_STOP, b"")]
assert not hand.servo_deadlines


commands.clear()
bench = Bench(["elbow", "updown"], lambda ident, data: commands.append((ident, data)),
              lambda *args, **kwargs: None, now=0)
for axis in ("elbow", "updown"):
    bench.receive(FRAME.pack(AXES[axis][3], 4, struct.pack("<f", 0)), 0)
move = {"op": "move", "axis": "elbow", "target": 90, "speed": 10}
for invalid in (move, {**move, "axis": "updown", "travel": 90, "speed_limit": 10}):
    try:
        bench.command(invalid, 0)
    except ValueError:
        pass
    else:
        raise AssertionError("Motion outside the selected or firmware range was accepted")
assert not commands
assert bench.command({**move, "travel": 90, "speed_limit": 10}, 0)
assert commands == [(0x240, struct.pack("<ff", 90, 10))]
assert bench.active["elbow"].timeout == 12

targets = {"updown": -10, "upper": 3, "elbow": 5, "wrist": 3}
sequence = list(build_sequence(targets))
assert all(step.axis != "leftright" for step in sequence)
previous = 0
for step in sequence:
    if step.axis == "updown" and step.kind == "move":
        assert abs(step.target - previous) <= 5
        previous = step.target
assert previous == -10
for axis, expected in (("elbow", 1), ("upper", 1), ("leftright", 1), ("updown", 7)):
    assert to_can_angle(axis, 3, zero=4) == expected
    assert from_can_angle(axis, expected, zero=4) == 3

commands.clear()
inverted_demo = DemoBench(DEMO_AXES, lambda ident, data: commands.append((ident, data)),
                          lambda *args, **kwargs: None, now=0)
inverted_demo.receive(FRAME.pack(AXES["upper"][3], 4, struct.pack("<f", 0)), 0)
inverted_demo.steps = iter(step for step in sequence if step.axis == "upper")
assert inverted_demo.tick(0)
assert commands == [(0x222, struct.pack("<ff", -3, 1))]

commands.clear()
events.clear()
demo = DemoBench(DEMO_AXES, lambda ident, data: commands.append((ident, data)),
                 lambda event, **fields: events.append(event), now=0)

def report_zero(when):
    for axis in DEMO_AXES:
        demo.receive(FRAME.pack(AXES[axis][3], 4, struct.pack("<f", 0)), when)

request = {"op": "start_demo", "targets": {**targets, "updown": 0, "upper": 0, "elbow": 0}}
try:
    demo.command(request, 0)
except ValueError:
    pass
else:
    raise AssertionError("Demo started without joint feedback")
assert not commands
report_zero(0)
assert demo.command(request, 0)
assert demo.tick(0)
assert [ident for ident, _ in commands] == list(range(0x261, 0x266))
for now in (1, 2, 3, 4):
    assert demo.command({"op": "heartbeat"}, now)
    report_zero(now)
assert demo.tick(4.2)
ident, token = commands[-1]
assert ident == AXES["updown"][2] and len(token) == 4
demo.receive(FRAME.pack(STOP_ACK["updown"], 4, bytes(4)), 4.3)
assert demo.tick(4.4) and commands[-1] == (ident, token)
demo.receive(FRAME.pack(STOP_ACK["updown"], 4, token), 4.5)
assert demo.tick(4.5)
assert commands[-1][0] == AXES["upper"][2]
assert demo.command({"op": "heartbeat"}, 5)
try:
    demo.tick(5.6)
except RuntimeError as error:
    assert "STOP acknowledgement" in str(error)
    demo.stop_active()
else:
    raise AssertionError("Demo continued without a matching STOP acknowledgement")
assert commands[-3:] == [(0x122, b""), (0x160, b""), (0x161, b"")]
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
