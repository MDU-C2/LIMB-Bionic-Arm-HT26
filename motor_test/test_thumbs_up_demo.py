import math
import struct
import unittest
from collections import deque
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch

import thumbs_up_demo as demo

from thumbs_up_demo import (
    ARM_AXES,
    arm_payload,
    build_motion_plan,
    hand_payload,
    waypoint_targets,
    wrist_payload,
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

    def test_wrist_demo_limits(self):
        self.assertEqual(struct.unpack('<ff', wrist_payload(3.0, 1.0)), (3.0, 1.0))
        for angle in (-1.0, 10.1, math.nan):
            with self.subTest(angle=angle), self.assertRaises(ValueError):
                wrist_payload(angle, 1.0)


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
    def test_plan_excludes_leftright_and_keeps_elbow_last(self):
        self.assertEqual(
            build_motion_plan(10.0, -3.0, 5.0),
            [
                ('updown', [10.0]),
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
            build_motion_plan(10.0, 11.0, 5.0)


class DemoSequenceTests(unittest.TestCase):
    def setUp(self):
        self.patches = ExitStack()
        self.addCleanup(self.patches.close)
        for owner, names in ((demo.tk, ('StringVar', 'Text')),
                             (demo.ttk, ('Label', 'Button'))):
            for name in names:
                self.patches.enter_context(patch.object(owner, name))
        self.patches.enter_context(patch.object(demo.messagebox, 'askyesno', return_value=True))
        self.error = self.patches.enter_context(patch.object(demo.messagebox, 'showerror'))
        self.now = 100.0
        self.patches.enter_context(patch.object(demo.time, 'monotonic', side_effect=lambda: self.now))
        args = SimpleNamespace(updown_target=10.0, upper_target=3.0, elbow_target=5.0,
                               wrist_target=3.0, speed=1.0,
                               verified=list(demo.REQUIRED_VERIFICATIONS))
        self.app = demo.DemoApp(Mock(), args)
        self.app.send = Mock(wraps=self.app.send)

    def test_complete_preview_never_actuates_leftright(self):
        self.app.start()
        for _ in range(30):
            if not self.app.running:
                break
            self.now = (self.app.arrival_time if self.app.phase == 'arm_move'
                        else self.app.deadline) + 0.01
            self.app.tick()
        self.assertFalse(self.app.running)
        self.assertEqual(self.app.phase, 'idle')
        self.error.assert_not_called()
        commands = self.app.send.call_args_list
        ids = [call.args[0] for call in commands]
        self.assertNotIn(0x221, ids)
        for ident in (0x220, 0x222, 0x240, 0x260, 0x261, 0x262, 0x263, 0x264, 0x265):
            self.assertIn(ident, ids)
        wrist_targets = [struct.unpack('<ff', call.args[1])[0]
                         for call in commands if call.args[0] == 0x260]
        self.assertEqual(wrist_targets, [3.0, 0.0])
        self.assertLess(ids.index(0x140), ids.index(0x260))
        self.assertLess(ids.index(0x160), len(ids) - 5)

    def test_complete_live_sequence_uses_status_and_matching_stop_tokens(self):
        messages = deque()
        bus = Mock()
        bus.recv.side_effect = lambda timeout: messages.popleft() if messages else None
        self.app.bus = bus
        self.app.can = SimpleNamespace(Message=lambda **kwargs: SimpleNamespace(**kwargs))
        self.app.feedback = {axis: (0.0, self.now) for axis in ARM_AXES}
        self.app.start()
        for _ in range(600):
            if not self.app.running:
                break
            self.now += 0.1
            self.app.feedback = {axis: (angle, self.now)
                                 for axis, (angle, _) in self.app.feedback.items()}
            if self.app.phase == 'arm_move' and self.now >= self.app.arrival_time:
                self.app.feedback[self.app.current_axis] = (self.app.wait_target, self.now)
            if self.app.phase == 'stop_ack':
                messages.append(SimpleNamespace(
                    arbitration_id=ARM_AXES[self.app.stop_axis][4],
                    data=self.app.stop_token, is_extended_id=False,
                    is_remote_frame=False, is_error_frame=False))
            self.app.tick()
        self.error.assert_not_called()
        self.assertFalse(self.app.running)
        self.assertEqual(self.app.phase, 'idle')
        ids = [call.args[0].arbitration_id for call in bus.send.call_args_list]
        self.assertNotIn(0x221, ids)
        self.assertIn(0x260, ids)
        self.assertEqual(ids[-5:], list(range(0x261, 0x266)))

    def test_live_start_needs_no_leftright_feedback_or_verification(self):
        self.app.bus = Mock()
        self.app.send = Mock()
        self.app.feedback = {axis: (0.0, self.now) for axis in ARM_AXES}
        self.app.start()
        self.error.assert_not_called()
        self.assertTrue(self.app.running)
        self.assertNotIn('leftright', demo.REQUIRED_VERIFICATIONS)

    def test_live_start_still_requires_elbow_feedback(self):
        self.app.bus = Mock()
        self.app.feedback = {axis: (0.0, self.now) for axis in ARM_AXES if axis != 'elbow'}
        self.app.start()
        self.error.assert_called_once()
        self.assertFalse(self.app.running)
        self.app.send.assert_not_called()

    def test_stop_all_includes_disabled_axis_and_servos(self):
        self.app.stop_all()
        ids = {call.args[0] for call in self.app.send.call_args_list}
        self.assertTrue({0x120, 0x121, 0x122, 0x140, 0x160, 0x161}.issubset(ids))
        self.assertNotIn(0x221, ids)

    def test_elbow_latch_blocks_second_live_demo(self):
        self.app.bus = Mock()
        self.app.send = Mock()
        self.app.request_axis_stop('elbow')
        self.assertTrue(self.app.elbow_stop_latched)
        self.app.start()
        self.error.assert_called_once()
        self.assertFalse(self.app.running)

    def test_interrupted_wrist_requires_reset_before_live_restart(self):
        self.app.bus = Mock()
        self.app.send = Mock()
        self.app.begin_wrist()
        self.app.stop_all()
        self.assertFalse(self.app.wrist_position_known)
        self.app.start()
        self.error.assert_called_once()

    def test_missing_stop_ack_aborts_before_wrist(self):
        self.app.bus = Mock()
        self.app.bus.recv.return_value = None
        self.app.send = Mock()
        self.app.running = True
        self.app.request_axis_stop('upper')
        self.now = self.app.deadline + 0.01
        self.app.tick()
        self.assertFalse(self.app.running)
        self.error.assert_called_once()
        self.assertNotIn(0x260, [call.args[0] for call in self.app.send.call_args_list])


if __name__ == '__main__':
    unittest.main()
