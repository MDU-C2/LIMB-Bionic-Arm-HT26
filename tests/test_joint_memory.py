# Majd
"""Synthetic CAN and stereo checks. No sockets, cameras, or physical movement."""

import csv
import json
import unittest
from io import StringIO
from pathlib import Path
from queue import SimpleQueue
from tempfile import TemporaryDirectory
from time import monotonic
from unittest.mock import Mock, patch

import cv2
import numpy as np

from aurora.robot.can_protocol import AXES, MOTOR_AXES, SERVO_AXES
from aurora.robot.joint_memory import (
    ESTIMATED,
    UNKNOWN,
    VERIFIED,
    JointMemory,
    memory_path,
    output_sample,
    read_snapshot,
    write_snapshot,
)
from aurora.robot.orin_connection import RemoteBench
from aurora.robot.pose_review import pose_angles
from aurora.robot.reference_check import ReturnCheck, camera_deltas


def steps(key, count):
    return dict(event="joint_steps", axis=key, count=count, steps_per_degree=100.)


def pwm(key, pulse=1500):
    return dict(event="servo_pwm", axis=key, pulse=pulse, lower=500, upper=2500)


class MemoryTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        directory = patch("aurora.robot.joint_memory.DIRECTORY", self.directory)
        directory.start()
        self.addCleanup(directory.stop)
        self.now = monotonic()

    def memory(self, axes=MOTOR_AXES):
        m = JointMemory("robot", "can0", axes)
        self.addCleanup(m.writer.shutdown)
        return m

    def reports(self, m):
        for key in AXES:
            m.observe(dict(event="angle", axis=key, angle=0), self.now)
            m.observe(steps(key, 0), self.now)
        for key in SERVO_AXES:
            m.observe(pwm(key), self.now)

    def test_roundtrip_all_ten_no_implicit_restore(self):
        m = self.memory()
        self.reports(m)
        taught = {"elbow": [0., 55.], "index": [700, 2100]}
        m.set_calibration({"elbow": -4}, {"thumb": 1}, {"elbow": -2}, taught, {"elbow": 2})
        m.confirm(self.now)
        self.assertEqual(m.status, VERIFIED)
        m.command("enable_motion", {})
        m.command("pose", {"targets": [{"axis": key} for key in MOTOR_AXES]})
        for i, key in enumerate(AXES, 1):
            m.observe(steps(key, -100 * i), self.now)
            m.observe(dict(event="angle", axis=key, angle=-.2), self.now)
            m.observe(dict(event="reached", axis=key, target=-3), self.now)
        for i, key in enumerate(SERVO_AXES):
            m.observe(pwm(key, 1500 + i), self.now)
            m.observe(dict(event="stopped", axis=key, reason="Timed servo STOP submitted"), self.now)
        m.command("disable_motion", {})
        m.close(True)
        history = read_snapshot(m.path)
        self.assertEqual(history["status"], ESTIMATED)
        self.assertTrue(history["clean_exit"])
        self.assertEqual(history["limits"], taught)
        self.assertEqual(history["calibration"]["arm_zero_can_deg"]["elbow"], -4)
        self.assertEqual(history["calibration"]["reference_can_deg"]["elbow"], -2)
        self.assertEqual(history["speed_caps"]["elbow"], 2)
        self.assertEqual(history["pending"], [])
        rows = history["joints"]
        self.assertEqual(len(rows), 10)
        self.assertEqual(rows["elbow"]["degrees"], 1.)
        self.assertEqual(rows["updown"]["degrees"], -2.)
        for i, key in enumerate(AXES, 1):
            self.assertEqual(rows[key]["count"], -100 * i)
            self.assertEqual(rows[key]["scale"], 100)
        for i, key in enumerate(SERVO_AXES):
            self.assertEqual(rows[key]["pulse"], 1500 + i)
        after = self.memory()
        self.reports(after)
        self.assertEqual(after.status, UNKNOWN)
        self.assertEqual(after.previous, history)
        self.assertFalse(after.data["calibration"])
        for operation in ("enable_motion", "move", "pose", "start_demo", "stream", "servo_jog"):
            with self.assertRaises(OSError):
                after.command(operation, {})
        after.command("stop", {"axis": "updown"})
        after.close(True)
        self.assertEqual(read_snapshot(m.path), history)

    def test_checkpoint_survives_without_shutdown_and_cannot_replay_pending_move(self):
        m = self.memory(["elbow"])
        self.reports(m)
        m.confirm(self.now)
        m.job.result(timeout=3)
        m.command("move", {"axis": "elbow", "target": -25.})
        m.observe(steps("elbow", -471), self.now + .1)
        m.flush(self.now + .1)
        m.job.result(timeout=3)
        # A new reader only has the file. Never run the shutdown handler.
        restarted = self.memory(["elbow"])
        self.assertFalse(restarted.previous["clean_exit"])
        self.assertEqual(restarted.previous["pending"], ["elbow"])
        self.assertEqual(restarted.previous["joints"]["elbow"]["count"], -471)
        self.assertFalse(restarted.active)
        self.assertEqual(restarted.status, UNKNOWN)
        with self.assertRaises(OSError):
            restarted.command("move", {"axis": "elbow"})

    def test_completion_checkpoint_is_written_before_disconnect(self):
        m = self.memory(["elbow"])
        self.reports(m)
        m.confirm(self.now)
        m.job.result(timeout=3)
        m.command("move", {"axis": "elbow", "target": -25.})
        m.observe(steps("elbow", -2500), self.now)
        m.observe(dict(event="reached", axis="elbow"), self.now)
        m.flush(self.now)
        m.job.result(timeout=3)
        doc = read_snapshot(m.path)
        self.assertEqual(doc["joints"]["elbow"]["count"], -2500)
        self.assertEqual(doc["pending"], [])
        self.assertFalse(doc["clean_exit"])
        m.command("disable_motion", {})
        self.reports(m)
        m.close(True)
        self.assertEqual(read_snapshot(m.path)["joints"]["elbow"]["count"], -2500)

    def test_data_loss_and_reboot_do_not_replace_last_outputs(self):
        m = self.memory(["elbow"])
        self.reports(m)
        m.confirm(self.now)
        m.command("move", {"axis": "elbow", "target": -35})
        m.observe(steps("elbow", -652), self.now)
        m.observe(dict(event="feedback_lost", message="link fault"), self.now)
        self.reports(m)
        with self.assertRaises(OSError):
            m.command("move", {"axis": "elbow"})
        m.close(False)
        doc = read_snapshot(m.path)
        self.assertFalse(doc["clean_exit"])
        self.assertEqual(doc["status"], UNKNOWN)
        self.assertEqual(doc["joints"]["elbow"]["count"], -652)

    def test_partial_session_retains_older_rows_without_combining_them(self):
        m = self.memory()
        self.reports(m)
        m.confirm(self.now)
        m.close(True)
        new = self.memory(["wrist"])
        new.confirm(self.now)
        new.observe(pwm("wrist", 1900), self.now)
        new.close(True)
        doc = read_snapshot(new.path)
        self.assertEqual(doc["joints"]["wrist"]["pulse"], 1900)
        self.assertNotEqual(doc["joints"]["index"]["session"], doc["session"])
        with self.assertRaisesRegex(ValueError, "Missing"):
            pose_angles(doc, {"wrist": dict(sim_zero=0., sim_per_robot=1.)})

    def test_stale_reference_or_elbow_fault_blocks_enable(self):
        m = self.memory(["elbow"])
        with self.assertRaises(OSError):
            m.confirm(self.now)
        self.reports(m)
        with self.assertRaises(OSError):
            m.confirm(self.now + 3)
        m.observe(dict(event="elbow_state", state="Step estimate lost"), self.now)
        with self.assertRaises(OSError):
            m.confirm(self.now)
        m.observe(dict(event="elbow_state", state="Ready"), self.now)
        m.confirm(self.now)
        m.flush(self.now + 3)
        self.assertEqual(m.status, UNKNOWN)
        m.close(True)
        self.assertFalse(read_snapshot(m.path)["clean_exit"])

    def test_stop_interrupted_and_normal_servo_jog(self):
        m = self.memory(["index"])
        self.reports(m)
        m.confirm(self.now)
        m.command("servo_jog", dict(axis="index", direction=1))
        m.observe(pwm("index", 1510), self.now)
        self.assertFalse(m.active)
        self.assertEqual(m.status, ESTIMATED)
        m.command("move", {"axis": "index"})
        m.command("stop", {"axis": "index"})
        m.observe(dict(event="stopped", axis="index", reason="STOP frame submitted"), self.now)
        self.assertFalse(m.confirmed)
        m.close(True)
        self.assertFalse(read_snapshot(m.path)["clean_exit"])

    def test_encoder_is_optional_independent_and_fresh(self):
        m = self.memory(["elbow"])
        self.reports(m)
        m.observe(steps("elbow", -400), self.now)
        self.assertIsNone(m.encoder_delta("elbow", self.now))
        event = dict(event="encoder_sample", axis="elbow", degrees=3., valid=True,
                     calibrated=True, age_s=.020)
        for invalid in [dict(calibrated=False), dict(valid=False), dict(degrees=float("nan")),
                        dict(age_s=10), dict(age_s=-3)]:
            m.observe({**event, **invalid}, self.now)
            self.assertIsNone(m.encoder_delta("elbow", self.now))
        m.observe(event, self.now)
        self.assertAlmostEqual(m.encoder_delta("elbow", self.now), -1.)
        self.assertFalse(m.confirmed)
        self.assertIsNone(m.encoder_delta("elbow", self.now + 2))
        m.confirm(self.now)
        m.close(True)
        self.assertEqual(read_snapshot(m.path)["joints"]["elbow"]["encoder_delta_deg"], -1.)

    def test_malformed_data_and_interrupted_file_replacement(self):
        self.assertNotEqual(memory_path("a", "can0"), memory_path("b", "can0"))
        self.assertNotEqual(memory_path("a", "can0"), memory_path("a", "can1"))
        for bad in [steps("elbow", True), steps("elbow", 2**40),
                    dict(steps("elbow", 1), steps_per_degree=0), pwm("wrist", 480),
                    dict(pwm("index"), upper=500), dict(event="angle", axis="upper", angle=float("nan"))]:
            self.assertIsNone(output_sample(bad))
        path = memory_path("robot", "can0")
        path.write_text("{", encoding="utf-8")
        broken = self.memory()
        self.assertIsNone(broken.previous)
        self.assertTrue(broken.error)
        broken.close(True)
        with patch.object(Path, "replace", side_effect=OSError("disk")), self.assertRaises(OSError):
            write_snapshot(path, {})
        self.assertEqual(path.read_text(encoding="utf-8"), "{")
        self.assertEqual(list(self.directory.iterdir()), [path])

    def test_remote_filters_passive_data_and_sends_no_history(self):
        remote = RemoteBench.__new__(RemoteBench)
        remote.memory = self.memory(["elbow"])
        remote.closed = False
        remote.process = Mock(stdin=StringIO())
        remote.events = SimpleQueue()
        remote.events.put((self.now, dict(pwm("thumb"), passive=True)))
        remote.events.put((self.now, dict(event="angle", axis="elbow", angle=0)))
        self.assertEqual(len(list(remote.drain())), 1)
        self.assertIn("thumb", remote.memory.samples)
        self.assertEqual(remote.process.stdin.getvalue(), "")
        with self.assertRaises(OSError):
            remote.send("enable_motion")
        remote.send("enable_motion", reference_confirmed=True)
        self.assertEqual(json.loads(remote.process.stdin.getvalue()), {"op": "enable_motion"})
        remote.send("move", axis="elbow", target=-1, speed=1)
        remote.send("stop", axis="elbow")
        self.assertEqual([json.loads(s)["op"] for s in remote.process.stdin.getvalue().splitlines()],
                         ["enable_motion", "move", "stop", "disable_motion"])
        remote.memory.close(True)


class ReferenceTests(unittest.TestCase):
    def test_camera_and_can_must_both_be_fresh(self):
        measured = dict(elbow_x=25.)
        self.assertEqual(camera_deltas(measured, {"elbow_x": 23.}, True), {"elbow_x": 2.})
        self.assertFalse(camera_deltas(measured, {}, True))
        self.assertFalse(camera_deltas(measured, {"elbow_x": 23.}, False))

    def test_real_detector_with_synthetic_depth_and_known_offset(self):
        with TemporaryDirectory() as folder:
            check = ReturnCheck(cv2, Path(folder) / "returns.csv")
            intrinsics = np.array([[500, 0, 320], [0, 500, 160], [0, 0, 1]])
            d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            depth = np.full((320, 640), 1000, dtype=np.uint16)
            for i, offset in enumerate((0, 5)):
                raw = np.full((320, 640), 255, dtype=np.uint8)
                for tag, x in enumerate((60, 410 + offset)):
                    raw[80:220, x:x + 140] = cv2.aruco.generateImageMarker(d, tag, 140)
                for k in range(5):
                    check.observe(raw, depth, intrinsics, i + k * .15)
                row = check.record(i + .7, {"elbow": ({"angle": -2}, i + .6)})
                self.assertAlmostEqual(row["distance_mm"], offset * 2)
            with check.path.open(encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual([r["sample"] for r in rows], ["baseline", "1"])
            self.assertEqual(float(rows[1]["elbow_deg"]), 2)
            check.observe(raw, None, intrinsics, 2.)
            with self.assertRaises(ValueError):
                check.record(2., {})
