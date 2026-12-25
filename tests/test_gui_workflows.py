# Majd
"""Exercise desktop forms through real offline workers and their saved artifacts."""

from __future__ import annotations

import csv
import gc
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import time
import tkinter as tk
import unittest
import zipfile
from pathlib import Path
from tkinter import ttk
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from aurora.gui.app import ProjectGui
from aurora.gui.project_tabs import ROBOT_MONITOR_KEY
from aurora.gui.tool_catalog import arguments_for
from aurora.gui.workflow_tools import WorkflowTools
from aurora.robot import motor_test


def button(parent, text):
    for child in parent.winfo_children():
        if isinstance(child, ttk.Button) and child.cget("text") == text:
            return child
        found = button(child, text)
        if found is not None:
            return found
    return None


class ToolValidationTests(unittest.TestCase):
    def test_cooperative_worker_can_spawn_a_noninteractive_helper_and_stop_cleanly(self):
        from aurora.recording.common import STOP_COMMAND

        code = """
import faulthandler, pathlib, subprocess, sys, time
from aurora.recording.common import enable_ctrl_break_as_interrupt
faulthandler.dump_traceback_later(2)
enable_ctrl_break_as_interrupt(stdin_stop=True)
time.sleep(0.1)
root = pathlib.Path(sys.argv[1])
value = subprocess.check_output([sys.executable, '-c', 'print(7)'], text=True, stdin=subprocess.DEVNULL)
(root / 'child_ready').write_text(value)
faulthandler.cancel_dump_traceback_later()
try:
    while True:
        time.sleep(0.01)
except KeyboardInterrupt:
    (root / 'closed').write_text('clean shutdown')
    raise SystemExit(130)
"""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            process = subprocess.Popen(
                [sys.executable, "-u", "-c", code, str(root)],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                env={**os.environ, "AURORA_GUI_CONTROL": "1"},
            )
            try:
                deadline = time.monotonic() + 5
                while not (root / "child_ready").is_file() and time.monotonic() < deadline:
                    time.sleep(0.01)
                if not (root / "child_ready").is_file():
                    process.kill()
                    output, _ = process.communicate(timeout=5)
                    self.fail(
                        "Worker could not spawn a child while its command pipe was idle: " + output
                    )
                output, _ = process.communicate(STOP_COMMAND, timeout=5)
                self.assertEqual(process.returncode, 130, output)
                self.assertEqual((root / "child_ready").read_text().strip(), "7")
                self.assertEqual((root / "closed").read_text(), "clean shutdown")
            finally:
                if process.poll() is None:
                    process.kill()
                process.communicate(timeout=5)

    def test_usb_diagnostic_form_uses_the_existing_controller_contract(self):
        from aurora.simulation.interactive.settings import parse_args

        args = parse_args(
            arguments_for(
                "serial_control",
                {
                    "port": "COM7",
                    "baud": 230400,
                    "side": "right",
                    "subject": "S03",
                    "mode": "Motor physics",
                    "upper_axis": "-x",
                    "forearm_axis": "z",
                    "weight": 0.4,
                },
            )
        )
        self.assertEqual(
            (args.control, args.transport, args.port), ("camera-imu", "serial", "COM7")
        )
        self.assertEqual((args.baud, args.side, args.subject), (230400, "right", "S03"))
        self.assertEqual((args.shoulder_twist_axis, args.wrist_twist_axis), ("-x", "z"))
        self.assertEqual(args.camera_weight, 0.4)
        self.assertEqual(args.mode, "dynamic")
        self.assertTrue(args.depth)

    def test_unsafe_form_combinations_are_rejected_before_a_child_starts(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "emg.csv"
            source.write_text("device_time,value\n0,2048\n")
            settings = {"source": str(source), "output": str(root / "derived")}
            for update in ({"window": "nan"}, {"overlap": 200}, {"noise": -1}):
                with self.subTest(update=update), self.assertRaises(ValueError):
                    arguments_for("process_emg", settings | update)
            with self.assertRaisesRegex(ValueError, "already exists"):
                arguments_for("bundle", {"source": str(source), "output": str(source)})
            with self.assertRaisesRegex(ValueError, "headless"):
                arguments_for("dmp_play", {"path": str(root), "loop": True, "headless": True})

    def test_summary_distinguishes_capture_completion_labels_and_camera_duplicates(self):
        summary = WorkflowTools.trial_summary(
            {
                "complete": True,
                "pace_condition": "fast",
                "task_completion_verified": False,
                "movement_labels": "not_reviewed",
                "camera_source_frame_count": 8,
                "camera_video_frame_count": 12,
            }
        )
        self.assertIn("Requested pace: fast", summary)
        self.assertIn("Capture complete: yes", summary)
        self.assertIn("Task completion independently verified: no", summary)
        self.assertIn("Movement labels: not_reviewed", summary)
        self.assertIn("Acquired RGB frames: 8", summary)
        self.assertIn("Encoded video frames (may include duplicates): 12", summary)


class NativeWorkflowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            root = tk.Tk()
        except tk.TclError as error:
            raise unittest.SkipTest(f"Native Tk unavailable: {error}") from error
        root.destroy()

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="aurora GUI Å ")
        self.addCleanup(self.temporary.cleanup)
        self.root = tk.Tk()
        self.root.withdraw()
        self.callback_errors, self.errors = [], []
        self.root.report_callback_exception = lambda *error: self.callback_errors.append(error)
        self.error_patch = patch(
            "tkinter.messagebox.showerror",
            side_effect=lambda title, message, **kw: self.errors.append((title, message)),
        )
        self.error_patch.start()
        self.addCleanup(self.error_patch.stop)
        self.gui = ProjectGui(
            self.root, preferences_path=Path(self.temporary.name) / "preferences.json"
        )
        self.addCleanup(self.close_gui)
        self.directory = Path(self.temporary.name)
        # Keep child logs and simulated recordings out of the operator's data.
        log_root = patch("aurora.gui.process_manager.REPOSITORY_ROOT", self.directory)
        log_root.start()
        self.addCleanup(log_root.stop)
        self.trial = self.directory / "original trial"
        (self.trial / "ble").mkdir(parents=True)
        self.source = self.trial / "ble/emg.csv"
        times = np.arange(4096) / 4000
        values = 2048 + 100 * np.sin(2 * np.pi * 125 * times)
        with self.source.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("device_time", "channel", "value"))
            writer.writerows(zip(times * 1e6, np.zeros(len(times), dtype=int), values, strict=True))
        (self.trial / "trial.json").write_text(
            json.dumps(
                {
                    "subject_id": "S01",
                    "trial_id": "T001",
                    "complete": False,
                    "pace_condition": "slow",
                }
            )
        )
        self.original = self.source.read_bytes()
        self.gui.recordings_root.set(str(self.trial))
        self.gui._refresh_recordings()
        self.pump(
            lambda: any(
                p == self.trial / "trial.json" for p in self.gui.recording_tree_paths.values()
            )
        )
        for item, path in self.gui.recording_tree_paths.items():
            if path == self.trial / "trial.json":
                self.gui.recordings_tree.selection_set(item)

    def test_serial_monitor_and_motor_panel_can_start_in_either_order(self):
        self.gui.robot_orin_host.set("robot@orin")
        self.gui.serial_port.set("COM9")
        motor = SimpleNamespace(key="tool:motor_test", name="Manual motor test",
                                kind="simulation", stopping=False)
        monitor = SimpleNamespace(key=ROBOT_MONITOR_KEY, name="Serial monitor",
                                   kind="serial-monitor", stopping=False, usb_port="COM9",
                                   log_path=None, process=Mock())
        monitor.process.poll.return_value = None
        unrelated = SimpleNamespace(key="analysis:review", kind="analysis", stopping=False)
        with (
            patch.object(self.gui, "_active_processes") as active,
            patch.object(self.gui, "_start_program", return_value=True) as launch,
            patch.object(self.gui, "_stop_processes") as stop,
        ):
            active.side_effect = lambda kind=None: [motor, unrelated] if kind is None else []
            self.gui._update_controls()
            self.assertTrue(self.gui.monitor_button.instate(["!disabled"]))
            self.assertTrue(self.gui.flash_button.instate(["disabled"]))
            self.gui.monitor_button.invoke()
            self.assertEqual(launch.call_args.kwargs["process_key"], ROBOT_MONITOR_KEY)
            self.assertEqual(launch.call_args.args[1], "serial-monitor")
            self.assertTrue(launch.call_args.kwargs["parallel"])
            view = self.gui.robot_monitor_window
            self.assertTrue(view.window.winfo_exists())
            launch.call_args.kwargs["on_line"]("Hand CAN RX ready\n")
            self.assertIn("Hand CAN RX ready", view.log.get("1.0", "end"))
            self.assertNotIn("Hand CAN RX ready", self.gui.log.get("1.0", "end"))

            active.side_effect = lambda kind=None: [monitor] if kind in (None, "serial-monitor") else []
            self.gui._open_live_robot_panel()
            self.assertEqual(launch.call_args.kwargs["process_key"], "tool:motor_test")
            self.assertTrue(launch.call_args.kwargs["parallel"])

            active.side_effect = lambda kind=None: [motor, monitor] if kind is None else []
            self.gui._update_controls()
            self.assertEqual(self.gui.monitor_button.cget("text"), "Show serial monitor")
            with patch.dict(self.gui.processes, {ROBOT_MONITOR_KEY: monitor}):
                view.window.withdraw()
                self.gui.monitor_button.invoke()
                self.assertIs(self.gui.robot_monitor_window, view)
                stop.assert_not_called()
                view.monitor_button.invoke()
                stop.assert_called_once_with([monitor])
                monitor.stopping = True
                self.gui._update_controls()
                self.assertTrue(view.monitor_button.instate(["disabled"]))
                self.assertTrue(self.gui.monitor_button.instate(["!disabled"]))

    def test_serial_window_routes_child_output_and_keeps_a_saved_log(self):
        self.gui.serial_port.set("COM9")
        real_start = self.gui._start_program

        def start_fixture(name, kind, command, **options):
            output = (
                "print('Listening on COM9 at 115200 baud.');"
                "print('Reconnected on COM10 at 115200 baud.');"
                "print('Received CAN 0x163: Index STOP handled')"
            )
            return real_start(name, kind, [sys.executable, "-u", "-c", output], **options)

        with (
            patch.object(self.gui, "_start_program", side_effect=start_fixture),
            patch.object(self.gui, "_stop_serial_dashboard") as stop_sensors,
            patch.object(self.gui, "_stop_ble_dashboard") as stop_ble,
        ):
            self.gui.monitor_button.invoke()
            managed = self.gui.processes[ROBOT_MONITOR_KEY]
            self.addCleanup(managed.log_path.unlink, missing_ok=True)
            self.pump(lambda: ROBOT_MONITOR_KEY not in self.gui.processes)
            stop_sensors.assert_not_called()
            stop_ble.assert_not_called()

        view = self.gui.robot_monitor_window
        line = "Received CAN 0x163: Index STOP handled"
        self.assertIn(line, view.log.get("1.0", "end"))
        self.assertIn(line, managed.log_path.read_text(encoding="utf-8"))
        self.assertNotIn(f"[{managed.name}] {line}", self.gui.log.get("1.0", "end"))
        self.assertEqual(view.port.get(), "COM10")
        self.assertEqual(managed.usb_port, "COM10")
        self.assertEqual(view.monitor_button.cget("text"), "Start monitoring")
        self.assertTrue(view.log_button.instate(["!disabled"]))

    def test_can_maintenance_preserves_serial_monitor_and_other_programs(self):
        host = {"host": "robot@orin", "channel": "can0"}
        self.gui.robot_orin_host.set(host["host"])
        monitor = SimpleNamespace(key=ROBOT_MONITOR_KEY, kind="firmware", can_writer=False, stopping=False)
        preview = SimpleNamespace(key="tool:other", kind="simulation", can_writer=False)
        motor = SimpleNamespace(key="tool:motor_test", name="Manual motor test", stopping=False,
                                can_writer=True, process=Mock(), can_pause_token=None)
        probe = SimpleNamespace(key="tool:elbow_can", name="CAN probe", can_writer=True, process=Mock())
        motor.process.poll.return_value = None
        probe.process.poll.return_value = None
        with (
            patch.object(self.gui, "_active_processes", return_value=[monitor, preview]) as active,
            patch.object(self.gui, "_start_program", return_value=True) as launch,
            patch.object(self.gui, "_stop_processes") as stop,
            patch.object(self.gui, "after") as schedule,
            patch.object(self.gui, "_send_process_input", return_value=True) as send,
            patch.dict(self.gui.processes, {motor.key: motor}),
            patch("tkinter.messagebox.askyesno", return_value=True),
            patch("tkinter.messagebox.showinfo"),
        ):
            self.assertTrue(self.gui.workflow.launch("robot_can_start", host))
            self.assertEqual(launch.call_args.args[1], "analysis")
            self.assertTrue(launch.call_args.kwargs["parallel"])
            stop.assert_not_called()
            self.assertTrue(self.gui.workflow.can_maintenance_pending)
            launch.call_args.kwargs["on_exit"]()
            launch.reset_mock()

            active.return_value.extend([motor, probe])
            self.assertTrue(self.gui.workflow.launch("robot_can_restart", host))
            stop.assert_called_once_with([probe])
            self.assertFalse(self.gui.workflow.launch("robot_can_start", host))
            launch.assert_not_called()
            self.assertEqual(send.call_args.args[0], motor.key)
            pause = json.loads(send.call_args.args[1])
            self.assertEqual(pause["command"], "pause-can")
            finish = schedule.call_args.args[1]
            finish()
            launch.assert_not_called()
            motor.can_pause_token = pause["token"]
            finish()
            launch.assert_not_called()
            probe.process.poll.return_value = 0
            finish()
            self.assertEqual(launch.call_args.kwargs["process_key"], "tool:robot_can_restart")
            self.assertTrue(launch.call_args.kwargs["parallel"])
            self.assertTrue(self.gui.workflow.can_maintenance_pending)
            launch.call_args.kwargs["on_exit"]()
            self.assertFalse(self.gui.workflow.can_maintenance_pending)
            self.assertEqual(json.loads(send.call_args.args[1]), {**pause, "command": "resume-can"})
            self.assertIsNone(motor.process.poll())

    def test_motor_panel_reconnects_without_replaying_and_can_use_boot_reference(self):
        panel = tk.Toplevel(self.root)
        panel.withdraw()
        self.addCleanup(lambda: panel.destroy() if panel.winfo_exists() else None)
        first, second = Mock(), Mock()
        for connection in (first, second):
            connection.process.poll.return_value = None
            connection.shutdown.return_value = True
            connection.drain.side_effect = [
                iter(({"event": "ready", "version": 4, "can_state": "ERROR-ACTIVE"},
                      {"event": "motion_session", "state": "enabled"},
                      {"event": "angle", "axis": "elbow", "angle": 4.0})),
                *[iter(()) for _ in range(40)],
            ]
        with (
            patch("aurora.robot.motor_test.tk.Tk", return_value=panel),
            patch("aurora.robot.motor_test.RemoteBench", side_effect=[first, second]) as connect,
            patch("aurora.robot.motor_test.enable_ctrl_break_as_interrupt") as controls,
            patch("sys.argv", ["motor_test", "--live", "--manual-zero", "--host", "robot@orin",
                               "--verified", "elbow"]),
            patch("builtins.print") as output,
        ):
            def exercise():
                zero = button(panel, "Set current pose as 0°")
                send = button(panel, "SEND ENTERED TARGETS")
                self.pump(lambda: zero.instate(["!disabled"]))
                zero.invoke()
                target = panel.grid_slaves(row=2, column=2)[0]
                target.insert(0, "2")
                self.assertTrue(send.instate(["!disabled"]))
                queue_message = controls.call_args.kwargs["on_command"]
                queue_message({"command": "pause-can", "token": "test-token"})
                self.pump(lambda: first.shutdown.called)
                self.assertTrue(send.instate(["disabled"]))
                output.assert_any_call("[AURORA-CAN-PAUSED] test-token", flush=True)
                queue_message({"command": "resume-can", "token": "test-token"})
                self.pump(lambda: connect.call_count == 2 and zero.instate(["!disabled"]))
                self.assertTrue(panel.winfo_exists())
                self.assertEqual(target.get(), "2")
                self.assertTrue(send.instate(["!disabled"]))
                second.send.assert_not_called()
                send.invoke()
                self.assertEqual(second.send.call_args.kwargs["target"], -2.0)

            with patch.object(panel, "mainloop", side_effect=exercise):
                motor_test.main()

    def test_teach_elbow_limits_survive_setting_a_movement_zero(self):
        from aurora.robot import motor_test, taught_limits

        panel = tk.Toplevel(self.root)
        panel.withdraw()
        self.addCleanup(lambda: panel.destroy() if panel.winfo_exists() else None)
        connection = Mock()
        connection.process.poll.return_value = None
        connection.shutdown.return_value = True
        angle = [0.0]
        connection.drain.side_effect = lambda **_: iter((
            {"event": "ready", "version": 5, "can_state": "ERROR-ACTIVE"},
            {"event": "motion_session", "state": "enabled"},
            {"event": "joint_steps", "axis": "elbow", "count": int(angle[0] * 250), "steps_per_degree": 250},
            {"event": "angle", "axis": "elbow", "angle": angle[0]},
        ))
        with (
            patch("aurora.robot.motor_test.tk.Tk", return_value=panel),
            patch("aurora.robot.motor_test.RemoteBench", return_value=connection),
            patch("aurora.robot.motor_test.enable_ctrl_break_as_interrupt"),
            patch("aurora.robot.motor_test.messagebox.askyesno", return_value=True),
            patch.object(taught_limits, "PROFILE_PATH", self.trial.parent / "test-robot-limits.json"),
            patch("sys.argv", ["motor_test", "--live", "--manual-zero", "--host", "teaching@orin",
                               "--verified", "elbow"]),
        ):
            def exercise():
                zero = button(panel, "Set current pose as 0°")
                self.pump(lambda: zero.instate(["!disabled"]))
                button(panel, "Teach limits…").invoke()
                zero.invoke()
                save = button(panel, "Save entered limits")
                entries = [item for item in save.master.winfo_children() if isinstance(item, ttk.Entry)]
                entries[0].insert(0, "0")
                entries[1].insert(0, "4")
                save.invoke()
                self.assertEqual(taught_limits.load_profile("teaching@orin", "can0"), {"elbow": [0, 4]})
                angle[0] = -1
                reading = panel.grid_slaves(row=2, column=1)[0]
                self.pump(lambda: "+250 steps" in reading.cget("text"))
                zero.invoke()
                target = panel.grid_slaves(row=2, column=2)[0]
                send = button(panel, "SEND ENTERED TARGETS")
                next(item for child in panel.winfo_children() for item in child.winfo_children()
                     if isinstance(item, ttk.Checkbutton) and item.cget("text") == "Arm targets in steps").invoke()
                target.insert(0, "-250")
                self.assertTrue(send.instate(["disabled"]))
                target.delete(0, "end")
                target.insert(0, "250")
                self.assertTrue(send.instate(["!disabled"]))
                send.invoke()
                self.assertEqual(connection.send.call_args.kwargs["target"], -2.0)
                self.assertEqual(connection.send.call_args.kwargs["target_steps"], -500)
                button(panel, "Done").invoke()

            with patch.object(panel, "mainloop", side_effect=exercise):
                motor_test.main()

    def test_timed_hand_control_works_without_optional_pwm_reports(self):
        from aurora.robot import motor_test

        panel = tk.Toplevel(self.root)
        panel.withdraw()
        self.addCleanup(lambda: panel.destroy() if panel.winfo_exists() else None)
        connection = Mock()
        connection.process.poll.return_value = None
        connection.shutdown.return_value = True
        events = iter(({"event": "ready", "version": 5, "can_state": "ERROR-ACTIVE"},))
        enabled_event = {"event": "motion_session", "state": "enabled"}
        connection.drain.return_value = events
        with (
            patch("aurora.robot.motor_test.tk.Tk", return_value=panel),
            patch("aurora.robot.motor_test.RemoteBench", return_value=connection),
            patch("aurora.robot.motor_test.enable_ctrl_break_as_interrupt"),
            patch("aurora.robot.motor_test.load_profile", return_value={}),
            patch("sys.argv", ["motor_test", "--live", "--manual-zero", "--host", "robot@orin",
                               "--verified", "wrist", "index", "middle"]),
        ):
            def exercise():
                open_hand = button(panel, "Open hand")
                self.pump(lambda: button(panel, "Enable motion").instate(["!disabled"]))
                self.assertTrue(open_hand.instate(["disabled"]))
                connection.drain.return_value = iter((enabled_event,))
                self.pump(lambda: open_hand.instate(["!disabled"]))
                open_hand.invoke()
                self.assertEqual(connection.send.call_args.args, ("pose",))
                self.assertEqual(connection.send.call_args.kwargs["targets"], [
                    {"axis": "index", "target": 0.0, "speed": 25.0},
                    {"axis": "middle", "target": 0.0, "speed": 25.0},
                ])
                wrist_row = 2 + 4
                panel.grid_slaves(row=wrist_row, column=2)[0].insert(0, "20")
                button(panel, "SEND ENTERED TARGETS").invoke()
                connection.send.assert_called_with("move", axis="wrist", target=20.0, speed=25.0)
                connection.drain.return_value = iter((
                    *({"event": "stopped", "axis": axis, "reason": "Timed servo STOP submitted"}
                      for axis in ("wrist", "index", "middle")),
                    {"event": "servo_pwm", "axis": "wrist", "pulse": 1500, "lower": 500, "upper": 2500},
                    {"event": "servo_pwm", "axis": "index", "pulse": 1900, "lower": 1100, "upper": 1900},
                    {"event": "servo_pwm", "axis": "middle", "pulse": 1700, "lower": 800, "upper": 1700},
                ))
                reading = panel.grid_slaves(row=wrist_row, column=1)[0]
                self.pump(lambda: "70.0° output" in reading.cget("text"))
                button(panel, "Set current pose as 0°").invoke()
                self.assertEqual(reading.cget("text"), "0.00°")
                panel.grid_slaves(row=wrist_row, column=2)[0].insert(0, "-10")
                button(panel, "SEND ENTERED TARGETS").invoke()
                connection.send.assert_called_with("move", axis="wrist", target=60.0, speed=25.0)

            with patch.object(panel, "mainloop", side_effect=exercise):
                motor_test.main()

    def pump(self, condition, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.root.update()
            if condition():
                self.assertEqual(self.callback_errors, [])
                return
            time.sleep(0.01)
        self.fail(
            f"GUI action timed out. Errors: {self.errors}; Activity: {self.gui.log.get('1.0', 'end')[-3500:]}"
        )

    def close_gui(self):
        for process in self.gui._active_processes():
            self.gui._kill_process_tree_if_running(process.process)
            process.process.wait(timeout=10)
        self.gui.close()
        self.gui = None
        self.root = None
        # Tk objects must be finalized on their owning thread between desktop cases.
        gc.collect()

    def form(self, key, values, via=None):
        if via:
            action = button(self.gui, via)
            self.assertIsNotNone(action, via)
            action.invoke()
            dialog = self.gui.workflow.dialogs[key]
        else:
            dialog = self.gui.workflow.show_tool(key)
        for name, value in values.items():
            variable = dialog.tool_variables[name]
            if isinstance(variable, dict):
                for option, selected in variable.items():
                    selected.set(option in value)
            else:
                variable.set(value)
        self.pump(lambda: str(dialog.run_button.cget("state")) == "normal")
        return dialog

    def run_form(self, key, values, via=None, expected_code=0):
        dialog = self.form(key, values, via)
        dialog.run_button.invoke()
        managed = self.gui.processes.get("tool:" + key)
        self.assertIsNotNone(managed, self.errors)
        self.pump(lambda: "tool:" + key not in self.gui.processes, timeout=90)
        self.assertEqual(managed.process.returncode, expected_code, "\n".join(managed.output_tail))
        self.assertEqual(self.source.read_bytes(), self.original)
        return managed

    def start_idle_recorder(self, trial, *, flood=False):
        """A real child emits the recorder contract without opening physical devices."""
        from aurora.recording.common import STOP_COMMAND

        code = """
import sys,time
from aurora.recording.common import announce_result,enable_ctrl_break_as_interrupt
from aurora.recording.cup_protocol import CupTrialGuide
from aurora.recording.record_cup_trials import emit
enable_ctrl_break_as_interrupt(stdin_stop=True)
for n in range(int(sys.argv[2])): print('progress',n)
announce_result(sys.argv[1])
emit('saved',path=sys.argv[1],complete=False)
guide=CupTrialGuide()
try:
    while True:
        emit('status',ready=True,recording=False,streams_ready=True,can_start=True,can_prepare=True,can_record=True,next_trial='T002',message='Synthetic recorder idle',protocol=guide.view())
        time.sleep(0.25)
except KeyboardInterrupt:
    raise SystemExit(130)
"""
        key = "recording:cup_trials"
        self.gui._start_program(
            "Synthetic idle recorder",
            "recording",
            [sys.executable, "-u", "-c", code, str(trial), "4000" if flood else "0"],
            process_key=key,
            stop_input=STOP_COMMAND,
        )
        owner = self.gui.processes[key]
        self.pump(
            lambda: (
                self.gui.session.selected_trial == trial / "trial.json"
                and self.gui.session.cup.status["can_record"]
            )
        )
        return owner

    def test_single_and_batch_capture_send_the_same_source_specific_settings(self):
        self.gui.recording_subject.set("S17")
        self.gui.recording_camera_side.set("right")
        self.gui.recording_output.set(str(self.directory / "raw output Å"))
        self.gui.recording_serial_port.set("COM9")
        self.gui.recording_serial_baud.set("230400")
        self.gui.recording_ble_device.set("AURORA test")
        self.gui.recording_emg_format.set("legacy-prefix")
        self.gui.recording_camera_depth.set(True)
        self.gui.recording_pose_model.set("Fast")
        self.gui.recording_grip_repeats.set("3")
        for filename in self.gui.recording_sources:
            with (
                self.subTest(filename=filename),
                patch.object(self.gui, "_release_ble_for", return_value=False),
                patch.object(self.gui, "_stop_serial_dashboard", return_value=True),
                patch.object(self.gui, "_start_program", return_value=True) as launch,
            ):
                self.gui.recording_grip_trial.set(filename == "record_ble_sensors.py")
                self.gui.recording_program.set(
                    next(
                        name
                        for name, path in self.gui.recording_programs.items()
                        if path.name == filename
                    )
                )
                for source, variable in self.gui.recording_sources.items():
                    variable.set(source == filename)
                self.gui.start_single_recording()
                single = launch.call_args
                self.gui.start_selected_recordings()
                batch = launch.call_args
                self.assertEqual(launch.call_count, 2)
                self.assertEqual(single.args[2], batch.args[2])
                environment = batch.kwargs["environment"]
                self.assertEqual(environment["AURORA_SUBJECT"], "S17")
                self.assertEqual(environment["AURORA_CAMERA_SIDE"], "right")
                self.assertEqual(
                    Path(environment["AURORA_OUTPUT_DIR"]), self.directory / "raw output Å"
                )
                self.assertEqual(environment["AURORA_SERIAL_PORT"], "COM9")
                self.assertEqual(environment["AURORA_SERIAL_BAUD"], "230400")
                if filename == "record_ble_sensors.py":
                    self.assertIn("--grip-trial", batch.args[2])
                    self.assertIn("legacy-prefix", batch.args[2])
                    self.assertNotIn("--pose-model", batch.args[2])
                elif filename == "record_oak_pose.py":
                    self.assertEqual(
                        batch.args[2][3:], ["--auto-start", "--pose-model", "0", "--depth"]
                    )
                else:
                    self.assertEqual(batch.args[2][3:], [])
        self.assertEqual(self.errors, [])

    def test_learning_action_launches_without_hardware_and_stops_cleanly(self):
        output = self.directory / "learning output Å"
        dialog = self.form(
            "sensor_learning",
            {"side": "right", "output": str(output)},
            via="Learn signals and mounting (no hardware)",
        )
        dialog.run_button.invoke()
        managed = self.gui.processes["tool:sensor_learning"]
        self.pump(
            lambda: any("Synthetic signal learning ready" in line for line in managed.output_tail)
        )
        self.assertIsNone(self.gui.ble_reader)
        self.assertFalse(output.exists())
        self.gui._stop_processes([managed])
        self.pump(lambda: managed.key not in self.gui.processes)
        self.assertEqual(managed.process.returncode, 0, managed.output_tail)
        self.assertEqual(self.errors, [])

    def test_replay_keeps_an_idle_recorder_connection_and_current_context(self):
        from test_recorded_control import make_trial

        trial = self.directory / "synthetic replay"
        trial.mkdir()
        make_trial(trial)
        self.pump(lambda: self.gui.simulation_python is not None)
        owner = self.start_idle_recorder(trial)
        self.assertEqual(str(self.gui.replay_button.cget("state")), "normal")
        self.gui.replay_button.invoke()
        key = "simulation:Recorded live control"
        self.assertIn(key, self.gui.processes)
        replay = self.gui.processes[key]
        self.pump(lambda: any("Initializing sensor window" in line for line in replay.output_tail))
        self.assertIsNone(owner.process.poll())
        self.gui._stop_processes([replay])
        self.pump(lambda: key not in self.gui.processes)
        self.assertIsNone(owner.process.poll())
        self.assertTrue(self.gui.session.context_locked)
        self.gui._stop_processes([owner])
        self.pump(lambda: owner.key not in self.gui.processes)
        self.assertEqual(self.errors, [])

    def test_shared_context_and_saved_event_carry_results_into_processing_and_review(self):
        button(self.gui, "Open workflow guide").invoke()
        guide = next(
            child
            for child in self.root.winfo_children()
            if isinstance(child, tk.Toplevel) and child.title() == "AURORA workflow guide"
        )
        self.assertTrue(guide.winfo_exists())
        guide.destroy()
        self.gui.recording_subject.set("S09")
        self.gui.recording_camera_side.set("right")
        self.gui.recording_output.set(str(self.directory / "captures Å"))
        dialog = self.gui.workflow.show_tool("movement_capture")
        self.assertIs(dialog.tool_variables["subject"], self.gui.recording_subject)
        self.assertIs(dialog.tool_variables["side"], self.gui.recording_camera_side)
        self.assertIn("captures Å", dialog.tool_variables["output"].get())
        button(dialog, "Cancel").invoke()
        self.assertNotIn("tool:movement_capture", self.gui.processes)
        owner = self.start_idle_recorder(self.trial, flood=True)
        self.assertEqual(self.gui.session.selected_trial, self.trial / "trial.json")
        self.assertGreater(self.gui.log_overruns, 0)
        self.pump(lambda: self.gui.workflow.selected_recording() == self.trial / "trial.json")
        process = self.form("process_emg", {})
        self.assertEqual(process.tool_variables["source"].get(), str(self.trial / "trial.json"))
        output = Path(process.tool_variables["output"].get())
        self.assertTrue(output.is_relative_to(self.directory / "captures Å" / "derived"))
        process.run_button.invoke()
        self.pump(lambda: "tool:process_emg" not in self.gui.processes)
        self.pump(lambda: self.gui.workflow.selected_recording() == output / "emg.filtered.csv")
        self.assertTrue((output / "emg.processing.json").is_file())
        button(self.gui, "Review current trial").invoke()
        self.pump(lambda: self.gui.workflow.selected_recording() == self.trial / "trial.json")
        bundle = self.form("bundle", {})
        self.assertEqual(bundle.tool_variables["source"].get(), str(self.trial / "trial.json"))
        button(bundle, "Cancel").invoke()
        self.assertEqual(self.source.read_bytes(), self.original)
        self.assertIsNone(owner.process.poll())
        self.gui._stop_processes([owner])
        self.pump(lambda: owner.key not in self.gui.processes)
        self.assertEqual(self.errors, [])

    def test_review_processing_and_spectrum_export_use_selected_settings(self):
        output = self.directory / "processed EMG"
        self.run_form(
            "process_emg",
            {
                "output": str(output),
                "lowcut": 30,
                "highcut": 400,
                "notch": 50,
                "window": 100,
                "overlap": 25,
                "noise": 7,
            },
            via="Process EMG",
        )
        metadata = json.loads((output / "emg.processing.json").read_text())
        self.assertEqual(
            {
                key: metadata[key]
                for key in (
                    "lowcut_hz",
                    "highcut_hz",
                    "window_ms",
                    "overlap_ms",
                    "noise_threshold_adc",
                    "samples",
                )
            },
            {
                "lowcut_hz": 30,
                "highcut_hz": 400,
                "window_ms": 100,
                "overlap_ms": 25,
                "noise_threshold_adc": 7,
                "samples": 4096,
            },
        )
        self.assertEqual(
            json.loads((output / "processing.run.json").read_text())["status"], "complete"
        )
        image = self.directory / "spectrum Å.png"
        self.run_form(
            "plot",
            {"sensor": "emg", "spectrum": True, "save": str(image)},
            via="Plot / export image",
        )
        self.assertGreater(image.stat().st_size, 1000)
        capture_root = self.gui.recording_output.get()
        self.gui.workflow.review_output()
        self.assertEqual(self.gui.recordings_root.get(), str(image.parent))
        self.assertEqual(self.gui.recording_output.get(), capture_root)
        self.assertEqual(self.errors, [])

    def test_bundle_action_exports_whole_selected_trial_and_reports_progress(self):
        output = self.directory / "trial bundle.zip"
        process = self.run_form("bundle", {"output": str(output)}, via="Export recording bundle")
        with zipfile.ZipFile(output) as archive:
            self.assertEqual(archive.read("recording/ble/emg.csv"), self.original)
            self.assertFalse(json.loads(archive.read("recording/trial.json"))["complete"])
        self.assertIn("Export: 2/2 files", "".join(process.output_tail))
        self.assertEqual(self.gui.workflow.last_output.get(), str(output))

    def test_dmp_fit_export_can_be_played_by_the_existing_headless_backend(self):
        source = self.directory / "angles"
        source.mkdir()
        elbow = 2 * np.sin(np.pi * np.linspace(0, 1, 201))
        np.savez(
            source / "angles.npz",
            elbow_rad=elbow,
            shoulder_rad=np.column_stack((elbow / 2, elbow / 3, elbow / 4)),
        )
        output = self.directory / "DMP export"
        self.run_form(
            "dmp_export", {"source": str(source), "output": str(output)}, via="Fit and export DMP"
        )
        trajectory = np.loadtxt(output / "trajectory.csv", delimiter=",", skiprows=1)
        self.assertGreater(trajectory[:, 1].max(), 1.4)
        playback = self.run_form(
            "dmp_play", {"path": str(output), "headless": True}, via="Play DMP trajectory"
        )
        self.assertIn("values clipped", "".join(playback.output_tail))
        self.assertEqual(self.errors, [])

    def test_backend_error_is_visible_and_stop_cancels_a_real_worker(self):
        output = self.directory / "invalid processing"
        self.run_form(
            "process_emg",
            {"output": str(output), "highcut": 3000},
            via="Process EMG",
            expected_code=1,
        )
        run = json.loads((output / "processing.run.json").read_text())
        self.assertEqual(run["status"], "failed")
        self.assertTrue(self.errors)
        self.assertIn(run["error"], self.errors[-1][1])
        dialog = self.form(
            "benchmark",
            {
                "seconds": 60,
                "steps": 10000,
                "repeats": 3,
                "output": str(self.directory / "cancelled.json"),
            },
        )
        dialog.run_button.invoke()
        managed = self.gui.processes["tool:benchmark"]
        self.pump(lambda: any("Measured sensor_core" in line for line in managed.output_tail))
        self.gui.stop_button.invoke()
        self.pump(lambda: "tool:benchmark" not in self.gui.processes, timeout=12)
        self.assertIsNotNone(managed.process.poll())
        self.assertIn("stopped", self.gui.status.get())
        self.assertEqual(str(self.gui.stop_button.cget("state")), "disabled")

    def test_recorded_replay_check_routes_to_sensor_processing_without_hardware(self):
        from test_recorded_control import make_trial

        replay = self.directory / "replay"
        replay.mkdir()
        make_trial(replay)
        output = self.directory / "replayed"
        self.run_form("replay_check", {"trial": str(replay), "output": str(output)})
        report = json.loads((output / "check.json").read_text())
        self.assertEqual(report["events_decoded"], 204)
        self.assertGreater(report["imu_ready_snapshots"], 0)
        self.assertEqual(self.errors, [])

    def test_keyboard_physics_settings_produce_telemetry_and_stop_cleanly(self):
        self.pump(lambda: self.gui.simulation_python is not None)
        self.gui.recording_output.set(str(self.directory / "simulation output"))
        self.gui.dynamic_simulation.set(True)
        self.gui.save_simulation_torque.set(True)
        self.gui.save_simulation_telemetry.set(True)
        self.gui.recording_camera_side.set("right")
        button(self.gui, "Start with keyboard").invoke()
        managed = self.gui.processes["simulation:Interactive task simulator"]
        self.pump(lambda: any("Torque CSV:" in line for line in managed.output_tail))
        paths = [
            Path(line.split(": ", 1)[1])
            for line in managed.output_tail
            if line.startswith(("Torque CSV:", "Physics telemetry:"))
        ]
        self.assertEqual(len(paths), 2)
        self.addCleanup(lambda: [path.unlink(missing_ok=True) for path in paths])
        self.pump(lambda: all(path.stat().st_size > 100 for path in paths))
        self.assertTrue(
            all(
                str(widget.cget("state")) == "disabled"
                for widget, _ in self.gui.workflow.context_widgets
            )
        )
        self.gui.stop_button.invoke()
        self.pump(lambda: managed.key not in self.gui.processes, timeout=12)
        self.assertIn("Simulation finished.", managed.output_tail)
        self.assertEqual(managed.process.returncode, 130)
        telemetry = next(path for path in paths if path.suffix == ".jsonl")
        rows = [json.loads(line) for line in telemetry.read_text().splitlines()]
        self.assertGreater(len(rows), 0)
        self.assertEqual(self.errors, [])

    def test_movement_model_selection_validates_training_manifest_and_weights(self):
        from aurora.gui.project_support import MOVEMENT_MODEL
        from aurora.ml.features import PREPROCESSING

        model = self.directory / MOVEMENT_MODEL.name
        model.write_bytes(MOVEMENT_MODEL.read_bytes())
        manifest = {
            "format_version": 1,
            "status": "complete",
            "preprocessing": PREPROCESSING,
            "artifacts": {model.name: hashlib.sha256(model.read_bytes()).hexdigest()},
        }
        (self.directory / "training.json").write_text(json.dumps(manifest))
        with patch("tkinter.filedialog.askopenfilename", return_value=str(model)):
            button(self.gui, "Review / select movement model").invoke()
        self.pump(lambda: button(self.root, "Use for movement-profile recognition") is not None)
        self.assertEqual(self.gui.movement_model_path, MOVEMENT_MODEL)
        button(self.root, "Use for movement-profile recognition").invoke()
        self.assertEqual(self.gui.movement_model_path, model)
        from test_movement_features import measured_frame

        references = self.directory / "reference profiles"
        references.mkdir()
        profile = {"user_id": "S01", "data": [measured_frame()] * 3}
        target = self.directory / "movement.json"
        target.write_text(json.dumps(profile))
        (references / "reference.json").write_text(json.dumps(profile))
        self.gui.motion_recording.set(str(target))
        self.gui.motion_references.set(str(references))
        self.gui.movement_threshold.set("0.123")
        self.pump(lambda: str(self.gui.analyze_motion_button.cget("state")) == "normal")
        self.gui.analyze_motion_button.invoke()
        managed = self.gui.processes["motion_ai:Movement recognition"]
        self.pump(lambda: managed.key not in self.gui.processes)
        self.assertEqual(managed.process.returncode, 0, managed.output_tail)
        self.assertIn("Prediction: S01", managed.output_tail)
        button(self.gui, "Use bundled model").invoke()
        model.write_bytes(b"invalid replacement weights")
        with patch("tkinter.filedialog.askopenfilename", return_value=str(model)):
            button(self.gui, "Review / select movement model").invoke()
        self.pump(lambda: bool(self.errors))
        self.assertEqual(self.gui.movement_model_path, MOVEMENT_MODEL)
        self.assertIn("do not match", self.errors[-1][1])

    def test_manual_joints_and_recorded_pose_route_to_existing_previews(self):
        from test_movement_features import measured_frame

        dialog = self.form("joints", {"step": 0.02}, via="Manual robot joint sliders")
        dialog.run_button.invoke()
        managed = self.gui.processes["tool:joints"]
        self.pump(lambda: any("Manual joint control ready" in line for line in managed.output_tail))
        self.gui.stop_button.invoke()
        self.pump(lambda: managed.key not in self.gui.processes)
        self.assertEqual(managed.process.returncode, 0)
        source = self.directory / "pose.json"
        source.write_text(json.dumps({"data": [measured_frame()] * 3}))
        playback = self.run_form(
            "pose_play",
            {"recording": str(source), "headless": True, "fps": 30},
            via="Play recorded camera pose",
        )
        self.assertIn("Playback finished; skipped 0 invalid frame(s)", playback.output_tail)
        self.assertEqual(self.errors, [])

    def test_lda_training_and_explicit_model_selection_keep_participant_evaluation(self):
        from test_emg_learning import recording

        data = self.directory / "reviewed"
        for index in range(3):
            recording(data, subject=f"S{index + 1:02}", seed=index)
        output = self.directory / "training run"
        self.run_form(
            "emg_train",
            {
                "data": str(data),
                "models": ["lda"],
                "features": ["basic"],
                "rate": 1000,
                "sequence": 1,
                "epochs": 1,
                "seed": 19,
                "output": str(output),
            },
            via="Compare EMG models",
        )
        report = json.loads((output / "training.json").read_text())
        self.assertEqual(report["status"], "complete")
        self.assertEqual({fold["subject_id"] for fold in report["folds"]}, {"S01", "S02", "S03"})
        model_file = output / "bundles/lda-basic/model.json"
        self.assertFalse(json.loads(model_file.read_text())["reviewed_for_live"])
        with patch("tkinter.filedialog.askopenfilename", return_value=str(model_file)):
            button(self.gui, "Review and select a live EMG model").invoke()
        self.pump(lambda: button(self.root, "Use this model for live EMG") is not None)
        self.assertIsNone(getattr(self.gui, "emg_model_path", None))
        button(self.root, "Use this model for live EMG").invoke()
        self.assertEqual(self.gui.emg_model_path, model_file.parent)
        self.assertTrue(json.loads(model_file.read_text())["reviewed_for_live"])
        button(self.gui, "Use calibrated EMG amplitude").invoke()
        self.assertIsNone(self.gui.emg_model_path)
        self.assertEqual(self.errors, [])


if __name__ == "__main__":
    unittest.main()
