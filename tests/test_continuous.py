# Majd
"""Desktop, Orin and replay contracts with no connected hardware."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from aurora.robot.mug_transfer import MugTransfer
from aurora.robot.target_stream import TargetStream
from aurora.robot.twin_learning import CUP, Follow, Rollout, fit_scale


class ContinuousTests(unittest.TestCase):
    def setUp(self):
        self.remote = Mock()
        self.stream = TargetStream()
        self.stream.supported = True

    def send(self, now, goal=8, stamp=None, key="updown"):
        self.stream.update(self.remote, key, now, (0, now if stamp is None else stamp),
                           goal, 5, dict(travel=10, speed_limit=5), (-9, 9), 0)

    def test_latest_target_no_queue_and_independent_axes(self):
        self.send(0)
        self.send(.1)
        self.send(.1, key="upper")
        self.assertEqual(self.remote.send.call_count, 2)
        self.stream.pending.pop("updown")
        self.send(.2, -8)
        self.assertEqual(self.remote.send.call_args.kwargs["target"], 0)
        self.assertEqual(self.remote.send.call_args.kwargs["speed"], 1.)
        self.stream.pending.pop("updown")
        self.send(.31, -8)
        self.assertAlmostEqual(self.remote.send.call_args.kwargs["target"], -.34 * 1.55)
        with self.assertRaisesRegex(ValueError, "acknowledge"):
            self.send(.7)

    def test_limits_and_feedback_fail_closed(self):
        for args in [(1, 8, 0), (1, 10), (1, np.nan), (1, 1, None, "elbow")]:
            with self.assertRaises(ValueError):
                self.send(*args)
        self.stream.supported = False
        with self.assertRaises(ValueError):
            self.send(1)
        self.remote.send.assert_not_called()

    def test_drag_trim_and_release(self):
        m = MugTransfer(self.remote, {"sim": {"elbow": 0}}, {"elbow": [0, 40]}, print)
        m.state = "enabled"
        m.stream.supported = True
        follow = Follow(m, {"elbow": {"sim_zero": 0, "sim_per_robot": 1}})
        tracker = SimpleNamespace(fresh=lambda t: True, pose={"elbow_x": 9}, stamp=1.)
        follow.update(1, tracker, 10, True)
        self.remote.send.assert_not_called()
        follow.axis = "elbow_x"
        for t in (1, 1.1, 1.2, 1.3, 1.4):
            tracker.stamp = t
            m.readings["elbow"] = {"angle": -10}, t
            follow.update(t, tracker, 10, True)
        self.assertAlmostEqual(self.remote.send.call_args.kwargs["target"], -10.34)
        with self.assertRaises(ValueError):
            follow.update(2., tracker, 12, True)
        follow.release()
        self.remote.send.assert_called_with("stop", axis="elbow")
        self.assertFalse(m.stream.started)

    def test_fit_and_reject_bad_calibrations(self):
        self.assertEqual(fit_scale([(0, 0), (5, -4), (10, -8)], -1), (-.8, 0.))
        for rows in [[(0, 0)], [(0, 0), (2, 2), (3, 3)], [(0, 0), (5, 5), (10, 10)]]:
            with self.assertRaises(ValueError):
                fit_scale(rows, -1)

    def test_christian_rollout_and_bounded_learning(self):
        r = Rollout(CUP)
        self.assertLess(r.sample(0)[0]["shoulder_z"], 0)
        r.samples = [(t, a - 2, b) for t, (a, b, _, _) in zip(r.time, r.q, strict=True)]
        r.learn()
        np.testing.assert_allclose(r.bias[:, 0], .4)
        np.testing.assert_allclose(r.bias[:, 1:], 0)
        with self.assertRaises(ValueError):
            r.learn()

    def test_orin_stream_cannot_replace_single_move_and_expires(self):
        root = Path(__file__).resolve().parents[1]
        with patch.object(sys, "path", [str(root/"scripts/orin"), str(root/"src/aurora/robot"), *sys.path]):
            from robot_link import Bench
        transmit, emit = Mock(), Mock()
        bench = Bench(["updown"], transmit, emit, 0)
        bench.feedback["updown"] = 0, 0
        data = dict(op="stream", axis="updown", target=.3, speed=1.)
        bench.command(dict(data, op="move"), 0)
        with self.assertRaises(ValueError):
            bench.command(data, .1)
        bench.stop("updown")
        bench.command(data, .1)
        bench.command(data, .2)
        emit.assert_called_with("stream_ack", axis="updown")
        with self.assertRaises(RuntimeError):
            bench.tick(.7)
        transmit.assert_called_with(0x120, b"")
        self.assertFalse(bench.active)
