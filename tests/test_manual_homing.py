# Majd
"""Exercise manual homing against synthetic CAN frames without a robot or SSH."""
import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from aurora.robot.can_protocol import AXES, MOTOR_AXES, STEP_COUNT_IDS, to_can_angle
from aurora.robot.manual_homing import checked_offsets
from aurora.robot.taught_limits import arm_bounds, check_arm_target

ROOT = Path(__file__).resolve().parents[1]
with patch.object(sys, "path", [str(ROOT / "scripts/orin"), str(ROOT / "src/aurora/robot"), *sys.path]):
    import robot_link as link


def frame(ident, data):
    return link.FRAME.pack(ident, len(data), data)


class ManualHomingTests(unittest.TestCase):
    def setUp(self):
        self.tx, self.events = Mock(), []

        def emit(event, **data):
            self.events.append(dict(event=event, **data))

        self.session = link.MotionSessionTransport(self.tx, MOTOR_AXES, emit)
        self.bench = link.Bench(MOTOR_AXES, self.session, emit, 0)
        self.home = link.ManualHoming(self.bench, self.session)
        self.data = dict(op="home_begin", bench_checked=True, travel=10, caps=dict.fromkeys(AXES, 5))
        self.counts = dict(updown=400, elbow=300, upper=0, leftright=-200)
        self.feedback(0)
        for board in range(3):
            self.board(board, 0, 0)

    def board(self, board, state, now):
        data = bytes((2, state, board + (7 if state else 1), 0, 0))
        self.session.observe(frame(link.MOTION_REPORT_IDS[board], data), now)

    def feedback(self, now):
        for axis, count in self.counts.items():
            self.bench.receive(frame(STEP_COUNT_IDS[axis], struct.pack("<if", count, 100.)), now)
            self.bench.receive(frame(AXES[axis][3], struct.pack("<f", count / 100)), now)
        self.bench.receive(frame(link.ELBOW_STATE_ID, bytes([0])), now)

    def start(self):
        self.feedback(0)
        self.home.begin(self.data, 0)
        for state in (2, 1):
            for board in (0, 1):
                self.board(board, state, .01)
        self.assertTrue(self.session.ready)
        self.feedback(.7)
        self.home.tick(.7)
        self.ticket = self.events[-1]["ticket"]

    def hold(self, axis="elbow", direction=1, now=.72):
        self.home.command(dict(op="home_hold", ticket=self.ticket, axis=axis, direction=direction), now)

    def test_isolated_arm_enable_and_keepalive(self):
        self.start()
        self.session.tick(.3)
        self.assertEqual(len(self.tx.call_args_list), 6)
        self.assertEqual({call.args[0] for call in self.tx.call_args_list}, {0x23E, 0x25E})
        self.assertNotIn("motion_session", [e["event"] for e in self.events])
        self.assertTrue(self.events[-1]["settled"])

    def test_cannot_start_without_checks_or_with_existing_motion(self):
        for invalid in [dict(bench_checked=False), dict(caps={}), dict(travel=float("inf"))]:
            with self.assertRaises(ValueError):
                self.home.begin({**self.data, **invalid}, 0)
        with self.assertRaises(ValueError):
            self.home.begin(self.data, 1)
        self.bench.servo_deadlines["index"] = 2.
        with self.assertRaises(ValueError):
            self.home.begin(self.data, .1)
        self.tx.assert_not_called()

    def test_rejects_normal_moves_servo_demos_and_conflicting_input(self):
        self.start()
        self.tx.reset_mock()
        for op in ("enable_motion", "move", "pose", "stream", "servo_jog", "start_demo"):
            with self.assertRaises(ValueError):
                self.home.command(dict(op=op), .72)
        self.tx.assert_not_called()
        self.hold()
        for axis, direction in [("elbow", -1), ("upper", 1), ("thumb", 1), ("elbow", True)]:
            now = self.home.next_prompt + .01
            self.feedback(now)
            self.home.deadline = now + .3
            self.home.tick(now)
            self.ticket = self.events[-1]["ticket"]
            with self.assertRaises(ValueError):
                self.hold(axis, direction, now)
        self.assertEqual(self.tx.call_count, 1)

    def test_signed_short_target_honours_lower_cap_and_boot_limit(self):
        self.data["caps"]["elbow"] = .5
        self.counts["elbow"] = -995
        self.start()
        self.hold()
        target, speed = struct.unpack("<ff", self.tx.call_args.args[1])
        self.assertAlmostEqual(target, -10.)
        self.assertEqual(speed, .5)
        self.assertEqual(self.tx.call_args.args[0] & 31, link.PROTECTED_MOVES.index(0x240))

    def test_watchdog_expiry_then_teardown_sends_stop_and_disarms(self):
        self.start()
        self.hold()
        target, speed = struct.unpack("<ff", self.tx.call_args.args[1])
        self.assertAlmostEqual(target, 2.8)
        self.assertEqual(speed, 1.)
        self.feedback(1.05)
        with self.assertRaisesRegex(RuntimeError, "expired"):
            self.home.tick(1.05)
        self.home.abort(1.05)
        self.assertEqual(self.tx.call_args_list[-3].args[0], AXES["elbow"][2])
        self.assertFalse(self.session.tokens)
        self.assertFalse(self.home.running)

    def test_old_ticket_never_authorizes_motion(self):
        self.start()
        self.feedback(.96)
        with self.assertRaisesRegex(ValueError, "expired"):
            self.hold(now=.96)
        self.ticket = self.events[-1]["ticket"]
        self.hold(now=.97)
        with self.assertRaisesRegex(ValueError, "expired"):
            self.hold(now=.98)

    def test_release_requires_matching_ack_and_new_stationary_feedback(self):
        self.start()
        self.hold("leftright")
        self.home.command(dict(op="home_release"), .74)
        ident, token = self.tx.call_args.args
        self.assertEqual(ident, 0x121)
        self.home.observe(frame(0x3A0, token), .75)
        self.home.observe(frame(0x3A1, bytes(4)), .75)
        self.assertTrue(self.home.pending)
        self.home.observe(frame(0x3A1, token), .76)
        self.assertFalse(self.home.pending)
        self.counts["leftright"] -= 3
        self.feedback(1)
        self.home.tick(1)
        self.assertFalse(self.events[-1]["settled"])
        self.feedback(1.7)
        self.home.tick(1.7)
        self.assertTrue(self.events[-1]["settled"])

    def test_lost_stop_or_feedback_blocks_homing(self):
        self.start()
        self.hold()
        self.home.release(.75)
        with self.assertRaisesRegex(ValueError, "fresh"):
            self.home.tick(1.4)
        self.feedback(1.6)
        with self.assertRaisesRegex(RuntimeError, "STOP"):
            self.home.tick(1.6)
        self.bench.receive(frame(link.ELBOW_STATE_ID, bytes([2])), 1.65)
        with self.assertRaisesRegex(ValueError, "estimate lost"):
            self.home.tick(1.65)

    def test_no_confirmation_in_motion_or_without_mark_check(self):
        self.start()
        with self.assertRaisesRegex(ValueError, "marks"):
            self.home.command(dict(op="home_confirm", ticket=self.ticket), .71)
        self.home.tick(.81)
        self.ticket = self.events[-1]["ticket"]
        self.hold(now=.82)
        self.home.tick(.92)
        with self.assertRaisesRegex(ValueError, "marks"):
            self.home.command(dict(op="home_confirm", marks_checked=True, ticket=self.events[-1]["ticket"]), .93)
        self.assertIsNone(self.home.reference)

    def test_new_zero_reuses_taught_limits_and_rejects_changed_counts(self):
        self.start()
        self.home.command(dict(op="home_confirm", marks_checked=True, ticket=self.ticket), .72)
        self.assertFalse(self.session.tokens)
        self.board(0, 0, .725)
        self.home.tick(.725)
        self.assertNotEqual(self.events[-1]["event"], "home_complete")
        with self.assertRaises(ValueError):
            self.home.check_enable(.725)
        self.board(1, 0, .73)
        self.home.tick(.73)
        self.assertEqual(self.events[-1]["event"], "home_complete")
        proof = self.events[-1]
        self.assertEqual(proof["tokens"], [1, 2])
        self.home.check_enable(.73, proof)
        with self.assertRaisesRegex(ValueError, "session changed"):
            self.home.check_enable(.73, dict(proof, tokens=[1, 3]))
        offsets = checked_offsets(self.events[-1]["offsets"], self.bench.feedback, .73)
        self.assertEqual(offsets, {k: v / 100 for k, v in self.counts.items()})
        reference = offsets["elbow"]
        bounds = [0, 6]
        self.assertEqual(arm_bounds("elbow", bounds, reference, 10), (-3, 3))
        check_arm_target("elbow", bounds, reference, to_can_angle("elbow", 6, zero=reference))
        with self.assertRaises(ValueError):
            check_arm_target("elbow", bounds, reference, -4)
        self.home.check_enable(.75)
        self.counts["elbow"] = 0
        self.feedback(.8)
        with self.assertRaisesRegex(ValueError, "counts changed"):
            self.home.check_enable(.85, proof)
        with self.assertRaises(ValueError):
            self.home.check_enable(.85)
        with self.assertRaises(ValueError):
            checked_offsets(offsets, self.bench.feedback, .85)

    def test_disarm_must_be_confirmed_and_can_be_cancelled(self):
        self.start()
        self.home.command(dict(op="home_confirm", marks_checked=True, ticket=self.ticket), .72)
        with self.assertRaisesRegex(RuntimeError, "disarm"):
            self.home.tick(2.3)
        self.home.command(dict(op="home_cancel"), 2.4)
        self.assertIsNone(self.home.reference)
        self.assertIsNone(self.home.disarming)
        self.assertNotIn("home_complete", [e["event"] for e in self.events])

    def test_partial_mug_plan_monitors_both_boards_without_enabling_unused_shoulder(self):
        session = link.MotionSessionTransport(self.tx, ["elbow", "index"], Mock())
        session.reports = self.session.reports.copy()
        bench = link.Bench(["elbow", "index"], session, Mock(), 0)
        bench.counts["elbow"] = self.bench.counts["elbow"]
        bench.step_feedback["elbow"] = self.bench.step_feedback["elbow"]
        home = link.ManualHoming(bench, session)
        home.check_enable(.1, dict(tokens=[1, 2], steps=self.bench.counts))
        session.enable(.1)
        self.assertEqual(set(session.tokens), {1, 2})
        home.tick(.2)
        session.reports[0] = 15, 0, .3
        with self.assertRaisesRegex(RuntimeError, "Idle arm board"):
            home.tick(.3)

    def test_desktop_requires_complete_finite_fresh_snapshot(self):
        offsets = {k: v / 100 for k, v in self.counts.items()}
        for bad in [{}, dict(offsets, elbow=float("nan")), dict(offsets, updown=64)]:
            with self.assertRaises(ValueError):
                checked_offsets(bad, self.bench.feedback, .1)
        with self.assertRaises(ValueError):
            checked_offsets(offsets, self.bench.feedback, 1.)

    def test_controller_reset_invalidates_idle_session(self):
        reset = frame(link.MOTION_REPORT_IDS[0], bytes((2, 0, 5, 0, 0)))
        with self.assertRaisesRegex(RuntimeError, "restarted"):
            self.session.observe(reset, .1)

    def test_cancel_does_not_confirm_or_leave_normal_motion_enabled(self):
        self.start()
        self.hold("upper")
        self.home.command(dict(op="home_cancel"), .74)
        self.assertFalse(self.session.ready)
        self.assertIsNone(self.home.reference)
        self.assertFalse(self.home.running)
        self.assertEqual(self.events[-1]["event"], "home_cancelled")
        self.assertEqual(self.tx.call_args_list[-3].args[0], AXES["upper"][2])

    def test_second_joint_change_interrupts_motion(self):
        self.start()
        self.hold("elbow")
        self.counts["upper"] += 1
        self.feedback(.8)
        with self.assertRaisesRegex(RuntimeError, "Another arm joint"):
            self.home.tick(.81)

    def test_two_degree_press_limit_stops_even_with_fresh_input(self):
        self.start()
        self.hold("updown")
        for i in range(1, 21):
            now = .72 + i * .1
            self.counts["updown"] += 10
            self.feedback(now)
            self.home.tick(now)
            self.ticket = self.events[-1]["ticket"]
            self.hold("updown", now=now)
        self.assertIsNone(self.home.held)
        self.assertEqual(self.events[-1]["event"], "home_limit")
        self.assertEqual(self.tx.call_args.args[0], AXES["updown"][2])

    def test_preview_uses_calibration_reference_in_operator_coordinates(self):
        from math import radians

        from aurora.robot.axis_mapping import MOTOR_TO_SIM
        from aurora.robot.pose_review import pose_angles

        doc = dict(calibration={"reference_can_deg": {"elbow": 3.}}, session="test",
                   joints=dict(elbow=dict(session="test", degrees=-2.)))
        with patch("aurora.robot.axis_mapping.simulator_target", side_effect=lambda _, k, v: v):
            self.assertAlmostEqual(pose_angles(doc, {})[MOTOR_TO_SIM["elbow"]], radians(1))

    def test_release_cancels_hold_and_ignores_later_moving_prompts(self):
        from aurora.robot.manual_homing import HomingPanel

        panel = HomingPanel.__new__(HomingPanel)
        panel.marks = {}
        panel.remote, panel.note, panel.refresh = Mock(), Mock(), Mock()
        panel.held, panel.ticket, panel.ending = ("elbow", 1), None, False
        panel.release()
        panel.observe(dict(event="home_prompt", moving=True, settled=False, ticket="late"))
        panel.remote.send.assert_called_once_with("home_release")
        self.assertIsNone(panel.held)
        self.assertIsNone(panel.ticket)

