import math
import struct
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch

import motor_control as panel

from motor_control import AXES, STOP_ACK_IDS, command_payload


class MotorCommandTests(unittest.TestCase):
    def test_servos_run_without_feedback_at_their_calibrated_limits(self):
        for name, maximum, max_speed in (
                ('wrist', 140.0, 100.0), ('thumb', 30.0, 40.0),
                ('index', 85.0, 40.0), ('middle', 90.0, 40.0),
                ('ring', 50.0, 40.0), ('pinky', 90.0, 120.0)):
            with self.subTest(name=name):
                self.assertEqual(
                    struct.unpack('<ff', command_payload(name, maximum, max_speed, live=True)),
                    (maximum, max_speed))
                for target, speed in ((-0.1, 1), (maximum + 0.1, 1),
                                      (0, max_speed + 0.1), (0, 0),
                                      (math.nan, 1), (0, math.inf)):
                    with self.assertRaises(ValueError):
                        command_payload(name, target, speed, live=True)

    def test_live_elbow_matches_current_firmware_and_requires_fresh_status(self):
        self.assertEqual(AXES['elbow'][1:], (0x240, 0x140, 0x4A0))
        self.assertEqual(STOP_ACK_IDS[0x3A3], 'elbow')
        self.assertEqual(
            struct.unpack('<ff', command_payload('elbow', -1.0, 0.5,
                                                live=True, readings={'elbow': (0.0, 100)}, now=100)),
            (-1.0, 0.5))
        for readings in ({}, {'elbow': (0.0, 98)}, {'elbow': (math.nan, 100)}):
            with self.subTest(readings=readings), self.assertRaises(ValueError):
                command_payload('elbow', 1, 0.5, live=True, readings=readings, now=100)

    def test_stepper_move_and_speed_limits_still_apply(self):
        for target, speed in ((10.1, 1), (0, 1.1), (6, 1), (math.inf, 1)):
            with self.subTest(target=target, speed=speed), self.assertRaises(ValueError):
                command_payload('updown', target, speed, live=True,
                                readings={'updown': (0.0, 100)}, now=100)

    def test_individual_servo_stop_ids_match_firmware(self):
        for name, actuation, stop in (
                ('wrist', 0x260, 0x160), ('thumb', 0x261, 0x162),
                ('index', 0x262, 0x163), ('middle', 0x263, 0x164),
                ('ring', 0x264, 0x165), ('pinky', 0x265, 0x166)):
            with self.subTest(name=name):
                self.assertEqual(AXES[name][1:], (actuation, stop, None))


class MotorPanelTests(unittest.TestCase):
    def setUp(self):
        self.patches = ExitStack()
        self.addCleanup(self.patches.close)
        self.root = Mock()
        self.bus = Mock()
        self.bus.recv.return_value = None
        can_module = SimpleNamespace(Bus=Mock(return_value=self.bus),
                                     Message=lambda **kwargs: SimpleNamespace(**kwargs))
        self.patches.enter_context(patch.dict('sys.modules', can=can_module))
        self.patches.enter_context(patch('sys.argv', ['motor_control.py', '--live',
                                                    '--verified', 'wrist', 'hand', 'elbow']))
        self.patches.enter_context(patch.object(panel.tk, 'Tk', return_value=self.root))
        self.patches.enter_context(patch.object(panel.tk, 'Text'))
        self.patches.enter_context(patch.object(panel.messagebox, 'askyesno', return_value=True))
        self.error = self.patches.enter_context(patch.object(panel.messagebox, 'showerror'))

        def variable(value):
            state = [value]
            return SimpleNamespace(get=lambda: state[0], set=lambda new: state.__setitem__(0, new))

        for name in ('StringVar', 'BooleanVar'):
            self.patches.enter_context(patch.object(panel.tk, name, side_effect=variable))
        self.widgets = {}
        for name in ('Label', 'Entry', 'Checkbutton', 'Button'):
            self.widgets[name] = self.patches.enter_context(
                patch.object(panel.ttk, name, side_effect=lambda *args, **kwargs: Mock()))
        panel.main()
        self.selections = [call.kwargs['variable'] for call in self.widgets['Checkbutton'].call_args_list]
        self.buttons = {call.kwargs['text']: call.kwargs['command']
                        for call in self.widgets['Button'].call_args_list}

    def test_verified_fingers_and_wrist_transmit_without_angle_status(self):
        for key in ('wrist', 'thumb', 'index', 'middle', 'ring', 'pinky'):
            self.selections[list(AXES).index(key)].set(True)
        self.buttons['START SELECTED']()
        self.error.assert_not_called()
        messages = [call.args[0] for call in self.bus.send.call_args_list]
        self.assertEqual([msg.arbitration_id for msg in messages], list(range(0x260, 0x266)))
        self.assertTrue(all(struct.unpack('<ff', msg.data) == (3.0, 25.0) for msg in messages))

    def test_stop_all_sends_all_motor_stops_and_prevents_reusing_latched_elbow(self):
        self.buttons['STOP ALL']()
        stops = {call.args[0].arbitration_id: call.args[0].data
                 for call in self.bus.send.call_args_list}
        self.assertTrue({0x120, 0x121, 0x122, 0x140, *range(0x160, 0x167)}.issubset(stops))
        self.assertEqual(len(stops[0x140]), 4)
        self.assertEqual(stops[0x160], b'')
        self.bus.send.reset_mock()
        self.selections[0].set(True)
        self.buttons['START SELECTED']()
        self.error.assert_called_once()
        self.assertIn('latched', self.error.call_args.args[1])
        self.bus.send.assert_not_called()


if __name__ == '__main__':
    unittest.main()
