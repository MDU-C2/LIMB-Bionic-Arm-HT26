# Majd
import struct
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from aurora.robot import taught_limits
from aurora.robot.can_protocol import to_can_angle
from aurora.robot.demo_sequence import DEMO_DEFAULTS, build_sequence


class TaughtLimitsTests(unittest.TestCase):
    def test_inverted_arm_range_uses_calibration_reference_after_zeroing(self):
        bounds = (-2, 8)
        reference = 5
        self.assertEqual(taught_limits.arm_bounds("elbow", bounds, reference, 6), (-3, 6))
        target = to_can_angle("elbow", 2, zero=0)
        taught_limits.check_arm_target("elbow", bounds, reference, target)
        with self.assertRaisesRegex(ValueError, "Elbow.*outside"):
            target = to_can_angle("elbow", 4, zero=0)
            taught_limits.check_arm_target("elbow", bounds, reference, target)

    def test_save_reload_and_scope_ranges_to_orin_and_channel(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "settings" / "limits.json"
            with patch.object(taught_limits, "PROFILE_PATH", path):
                taught_limits.save_range("robot@orin", "can0", "elbow", 0, 20)
                taught_limits.save_range("robot@orin", "can0", "index", 1200, 1800)
                self.assertEqual(taught_limits.load_profile("robot@orin", "can0"),
                                 {"elbow": [0, 20], "index": [1200, 1800]})
                self.assertEqual(taught_limits.load_profile("robot@orin", "can1"), {})
                with self.assertRaises(ValueError):
                    taught_limits.save_range("robot@orin", "can0", "elbow", 10, 20)
                self.assertEqual(taught_limits.load_profile("robot@orin", "can0")["elbow"], [0, 20])

    def test_demo_finger_frames_respect_reversed_pwm_range(self):
        bounds = taught_limits.servo_angle_bounds("index", (1300, 1800), 1100, 1900)
        steps = list(build_sequence(DEMO_DEFAULTS, {"index": bounds}))
        for step, expected in ((steps[0], bounds[0]), (steps[-1], bounds[1])):
            target, _ = struct.unpack("<ff", dict(step.frames)[0x262])
            self.assertAlmostEqual(target, expected, places=5)
        with self.assertRaises(ValueError):
            taught_limits.check_servo_target("index", bounds, 0)
