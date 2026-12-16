# Majd
"""Offline regression checks for the camera gate and waypoint playback."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from aurora.gui.tool_catalog import arguments_for
from aurora.robot.mug_pickup import PickupGate, table_targets
from aurora.robot.mug_transfer import MugTransfer, STAGES, load_plan


MUG = {"bbox_xyxy": [45, 45, 55, 55]}
OTHER_MUG = {"bbox_xyxy": [78, 78, 92, 92]}


def waypoints():
    plan = {stage: {"elbow": 2} for stage in STAGES}
    plan.update(open={"index": 0}, grasp={"index": 5}, release={"index": 0})
    return plan


class PickupGateTests(unittest.TestCase):
    def test_table_coordinates_from_front_camera(self):
        corners = [(0, 0), (660, 0), (660, 560), (0, 560)]
        bbox = (400, 160, 480, 280)
        marks = table_targets(corners, bbox, (200, 160))
        for value, expected in zip(marks, [440 / 660, .5, 200 / 660, 400 / 560], strict=True):
            self.assertAlmostEqual(value, expected, places=6)
        with self.assertRaises(ValueError):
            table_targets(corners[::-1], bbox, (200, 160))
        with self.assertRaises(ValueError):
            table_targets(corners, bbox, (-50, 160))

    def test_table_settings_are_simulation_only(self):
        self.assertIn("--gap", arguments_for("v11_play", {"gap": "30"}))
        with self.assertRaises(ValueError):
            arguments_for("v11_play", {"width": -1})

    def test_requires_fresh_unique_detection_in_the_marked_area(self):
        gate = PickupGate((0.5, 0.5))
        for stamp in (1, 1, 1, 1):
            gate.observe([MUG], 100, 100, stamp, stamp)
        self.assertFalse(gate.ready(1))
        for stamp in (1.1, 1.2, 1.3):
            gate.observe([MUG], 100, 100, stamp, stamp)
        self.assertTrue(gate.ready(1.3))
        self.assertFalse(gate.ready(2.1))
        gate.observe([MUG], 100, 100, 2.2, 2.2)
        self.assertFalse(gate.ready(2.2))
        gate.observe([MUG, OTHER_MUG], 100, 100, 2.3, 2.3)
        self.assertEqual(gate.count, 0)
        gate.observe([OTHER_MUG], 100, 100, 2.4, 2.4)
        self.assertFalse(gate.ready(2.4))

    def test_recorded_video_cannot_be_used_for_physical_mode(self):
        with self.assertRaisesRegex(ValueError, "live camera"):
            arguments_for("mug_pickup", {"live": True, "host": "orin", "video": "mug.mp4", "plan": "plan.json"})


class TransferTests(unittest.TestCase):
    def setUp(self):
        self.remote = Mock()
        self.remote.process.poll.return_value = None
        self.remote.drain.return_value = []
        self.transfer = MugTransfer(self.remote, waypoints(), {"elbow": [0, 30], "index": [1100, 1900]}, Mock())
        self.transfer.connected = True
        self.transfer.state = "enabled"
        self.transfer.readings = {
            "elbow": ({"angle": 0}, 10),
            "index": ({"lower": 1100, "upper": 1900, "pulse": 1900}, 10),
        }
        clock = patch("aurora.robot.mug_transfer.monotonic", return_value=10.4)
        clock.start()
        self.addCleanup(clock.stop)

    def test_plan_requires_a_real_grip(self):
        plan = dict(pickup_center=[0.5, 0.5], pickup_radius=0.07, waypoints=waypoints())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "mug.json"
            path.write_text(json.dumps(plan), encoding="utf-8")
            self.assertEqual(load_plan(path)[2], waypoints())
            plan["waypoints"]["grasp"]["index"] = 0
            path.write_text(json.dumps(plan), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Grasp must close"):
                load_plan(path)

    def test_validates_all_waypoints_before_sending_any_pose(self):
        self.transfer.waypoints["retreat"]["elbow"] = 40
        with self.assertRaisesRegex(ValueError, "outside the taught range"):
            self.transfer.start()
        self.remote.send.assert_not_called()

    def test_servo_requires_pwm_and_arm_target_is_inverted_once(self):
        self.transfer.start()
        self.remote.send.assert_called_once_with("pose", targets=[dict(axis="index", target=0, speed=15.0)])
        self.remote.drain.return_value = [
            {"event": "servo_pwm", "axis": "index", "pulse": 1900, "lower": 1100, "upper": 1900},
            {"event": "stopped", "axis": "index", "reason": "Timed servo STOP submitted"},
        ]
        self.transfer.tick()
        self.remote.send.assert_called_with(
            "pose", targets=[dict(axis="elbow", target=-2, speed=1.0, travel=90.0)]
        )

    def test_timed_stop_without_pwm_confirmation_never_advances(self):
        self.transfer.start()
        self.remote.drain.return_value = [
            {"event": "stopped", "axis": "index", "reason": "Timed servo STOP submitted"},
        ]
        with self.assertRaisesRegex(ValueError, "waypoint unconfirmed"):
            self.transfer.tick()
        self.remote.send.assert_called_once()


if __name__ == "__main__":
    unittest.main()
