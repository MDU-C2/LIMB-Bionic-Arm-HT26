import math
import struct
import unittest

from thumbs_up_demo import (
    ARM_AXES,
    arm_payload,
    build_motion_plan,
    hand_payload,
    waypoint_targets,
)


class PayloadTests(unittest.TestCase):
    def test_arm_payload_is_two_little_endian_floats(self):
        self.assertEqual(struct.unpack('<ff', arm_payload(5.0, 1.0)), (5.0, 1.0))

    def test_arm_payload_rejects_unsafe_values(self):
        for target, speed in ((10.1, 1.0), (0.0, 1.1), (math.nan, 1.0), (0.0, 0.0)):
            with self.subTest(target=target, speed=speed):
                with self.assertRaises(ValueError):
                    arm_payload(target, speed)

    def test_hand_payload_checks_each_calibration(self):
        self.assertEqual(struct.unpack('<ff', hand_payload('index', 85.0, 25.0)),
                         (85.0, 25.0))
        with self.assertRaises(ValueError):
            hand_payload('thumb', 31.0, 25.0)
        with self.assertRaises(ValueError):
            hand_payload('index', 85.0, 41.0)


class WaypointTests(unittest.TestCase):
    def test_ten_degree_move_uses_five_degree_steps(self):
        self.assertEqual(waypoint_targets(0.0, 10.0), [5.0, 10.0])

    def test_negative_and_nonzero_start(self):
        self.assertEqual(waypoint_targets(2.0, -8.0), [-3.0, -8.0])
        self.assertEqual(waypoint_targets(-2.0, 10.0), [3.0, 8.0, 10.0])

    def test_every_step_respects_limit(self):
        start = -7.3
        points = waypoint_targets(start, 9.9)
        for previous, point in zip([start] + points, points):
            self.assertLessEqual(abs(point - previous), 5.0)


class FullArmPlanTests(unittest.TestCase):
    def test_plan_moves_every_arm_axis_in_safe_order(self):
        self.assertEqual(
            build_motion_plan(10.0, 3.0, -3.0, 5.0),
            [
                ('updown', [10.0]),
                ('leftright', [3.0, 0.0]),
                ('upper', [-3.0, 0.0]),
                ('elbow', [5.0]),
            ],
        )

    def test_every_axis_has_unique_can_ids(self):
        for index in range(1, 5):
            ids = [config[index] for config in ARM_AXES.values()]
            self.assertEqual(len(ids), len(set(ids)))

    def test_plan_rejects_out_of_range_axis(self):
        with self.assertRaises(ValueError):
            build_motion_plan(10.0, 3.0, 11.0, 5.0)


if __name__ == '__main__':
    unittest.main()
