# Majd
"""Cross-panel manual reference and mug playback, with no SSH or hardware."""

import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import Mock, patch

from aurora.robot.can_protocol import AXES, SERVO_JOG_PROTOCOL_VERSION
from aurora.robot.joint_memory import JointMemory
from aurora.robot.mug_home import home_path, invalidate_home, load_home, save_home
from aurora.robot.mug_rehearsal import MemoryBench
from aurora.robot.mug_transfer import GRIP_STAGES, STAGES, MugTransfer


class MugHomeTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        for setting, value in (("aurora.robot.joint_memory.DIRECTORY", Path(folder.name)),
                               ("aurora.robot.mug_transfer.monotonic", Mock(return_value=10.))):
            context = patch(setting, value)
            context.start()
            self.addCleanup(context.stop)
        self.address = ("lab", "can0")
        self.zeros = dict(elbow=3, leftright=-2, upper=4, updown=6)
        steps = {k: [v * 100, 100.] for k, v in self.zeros.items()}
        limits = {k: dict(travel=10, speed_limit=.5 if k == "upper" else 3.) for k in AXES}
        save_home(*self.address, dict(offsets=self.zeros, steps=steps, tokens=[42, 123]), limits)
        self.home = load_home(*self.address)
        self.remote = MemoryBench({"index": (1100, 1900), "wrist": (1100, 1900)})
        self.remote.memory = JointMemory(*self.address, AXES)
        self.remote.events[0]["mug_home"] = True
        for axis, (count, scale) in steps.items():
            self.remote.memory.observe(dict(event="joint_steps", axis=axis, count=count,
                                            steps_per_degree=scale), 9.9)
            self.remote.events.append(dict(event="angle", axis=axis, angle=self.zeros[axis]))
        self.taught = {k: [0, 6] for k in AXES}
        self.taught.update(index=[1100, 1900], wrist=[1100, 1900])
        self.plan = {stage: dict(elbow=6, leftright=2, updown=2, upper=1, wrist=3)
                     for stage in STAGES if stage not in GRIP_STAGES}
        self.plan.update(open={"index": 0}, grasp={"index": 5}, release={"index": 0})
        self.motion = MugTransfer(self.remote, self.plan, self.taught, Mock(), home=self.home)
        self.motion.tick()

    def test_live_handoff_uses_one_profile_and_closes_the_bench(self):
        with patch("aurora.robot.orin_connection.RemoteBench") as bench:
            bench.return_value.taught = self.taught
            with ExitStack() as stack:
                motion = MugTransfer.connect(stack, *self.address, None, self.plan, Mock())
                self.assertEqual(motion.home, self.home)
                self.assertEqual(motion.taught, self.taught)
                bench.assert_called_once_with(*self.address, sorted(motion.axes), password=None)
                bench.return_value.send.assert_not_called()
            bench.return_value.shutdown.assert_called_once_with()

    def test_invalid_home_blocks_connection_before_ssh(self):
        invalidate_home(*self.address)
        with patch("aurora.robot.orin_connection.RemoteBench") as bench, ExitStack() as stack:
            with self.assertRaisesRegex(ValueError, "manual homing"):
                MugTransfer.connect(stack, *self.address, None, self.plan, Mock())
            bench.assert_not_called()

    def test_round_trip_all_stages_signed_angles_and_pwm(self):
        self.motion.enable(reference_confirmed=True)
        self.assertEqual(self.remote.requests[0]["mug_home"], self.home.proof)
        self.assertEqual(self.remote.memory.data["calibration"]["reference_can_deg"], self.zeros)
        self.motion.tick()
        self.motion.start()
        for _ in range(len(STAGES) + 1):
            self.motion.tick()
        self.assertEqual(self.motion.state, "disabled")
        self.assertEqual(len(self.remote.frames), len(STAGES))
        for stage, request in zip(STAGES, self.remote.requests[1:-1], strict=True):
            sent = {item["axis"]: item for item in request["targets"]}
            if stage in GRIP_STAGES:
                self.assertEqual(sent["index"]["target"], self.plan[stage]["index"])
                continue
            self.assertEqual({k: v["target"] for k, v in sent.items()},
                             dict(elbow=-3, leftright=-4, updown=8, upper=3, wrist=3))
            self.assertEqual(sent["upper"]["speed"], .5)
            self.assertEqual(sent["elbow"]["travel"], 10)
            self.assertEqual(sent["wrist"]["speed"], 15)
        self.assertEqual(self.motion.commanded["elbow"], 6)
        self.assertEqual(self.motion.readings["elbow"][0]["angle"], -6)
        with self.assertRaisesRegex(ValueError, "repeat manual homing"):
            self.motion.enable(reference_confirmed=True)

    def test_no_enable_when_helper_cannot_verify_the_reference(self):
        self.remote.events = [dict(event="ready", version=SERVO_JOG_PROTOCOL_VERSION)]
        motion = MugTransfer(self.remote, self.plan, self.taught, Mock(), home=self.home)
        with self.assertRaisesRegex(ValueError, "Update"):
            motion.tick()
        self.assertFalse(motion.connected)

    def test_preflight_checks_last_stage_against_both_limits(self):
        for axis, target, reason in [("elbow", 7, "taught"), ("updown", 5, "boot")]:
            with (self.subTest(axis=axis), patch.dict(self.plan["retreat"], {axis: target}),
                  self.assertRaisesRegex(ValueError, reason)):
                self.motion.enable(reference_confirmed=True)
        self.assertFalse(self.remote.requests)

    def test_requires_matching_counts_scale_freshness_and_confirmation(self):
        memory = self.remote.memory
        with self.assertRaisesRegex(ValueError, "Confirm"):
            self.motion.enable()
        for key in ("count", "scale"):
            with patch.dict(memory.samples["upper"], {key: 101}), self.assertRaisesRegex(ValueError, "STEP"):
                self.motion.enable(reference_confirmed=True)
        memory.step_stamps["upper"] = 9.
        with self.assertRaisesRegex(ValueError, "STEP"):
            self.motion.enable(reference_confirmed=True)
        self.assertFalse(self.remote.requests)

    def test_recheck_before_open_even_when_plan_omits_changed_axis(self):
        for row in self.plan.values():
            row.pop("upper", None)
        self.motion.axes.discard("upper")
        self.motion.enable(reference_confirmed=True)
        self.motion.tick()
        self.remote.memory.samples["upper"]["count"] += 1
        with self.assertRaisesRegex(ValueError, "STEP"):
            self.motion.start()
        self.assertEqual([r["op"] for r in self.remote.requests], ["enable_motion", "disable_motion"])

    def test_isolated_connection_and_no_fallback_after_invalidation(self):
        self.assertIsNone(load_home("other", "can0"))
        self.assertIsNone(load_home("lab", "can1"))
        invalidate_home(*self.address)
        with self.assertRaisesRegex(ValueError, "manual homing"):
            load_home(*self.address)
        home_path(*self.address).write_text("{", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "manual homing"):
            load_home(*self.address)
