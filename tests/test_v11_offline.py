# Majd
"""Offline checks for joint conventions, calibration, feedback and video alignment."""

import hashlib
import json
import struct
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from aurora.robot import v11_check as checks
from aurora.robot.axis_mapping import feedback_estimates
from aurora.robot.can_protocol import MOTOR_AXES
from aurora.robot.mug_rehearsal import rehearse
from aurora.simulation.dmp.v11_compare import time_map
from aurora.simulation.dmp.v11_trials import cases, sweep


class OfflineTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.out = Path(self.temp.name)
        self.config = checks.example()
        self.phases = np.repeat(checks.PHASES, 4)
        self.q = np.tile([0., 75., 40., 0., 90., 0.], (len(self.phases), 1))
        self.q[self.phases == "reach", :5] = [35., 53., 22., -7., 75.]
        self.q[self.phases == "hold", -1] = 1.2
        n = len(self.phases[::4])
        self.trace = dict(commands=self.q, phases=self.phases, grip_rad=1.2, hz=240,
                          trajectory=np.column_stack([np.arange(n) / 60, self.q[::4]]),
                          cup=np.zeros((n, 7)), fingers=np.zeros((n, 13)), table=[60, 60, 72, 28],
                          markers=[], lab_geometry=checks.LAB_GEOMETRY)

    def test_signed_conversions_and_all_fingers(self):
        sim, targets = checks.convert(self.trace, self.config)
        self.assertEqual(targets.keys(), MOTOR_AXES.keys())
        self.assertEqual(sim["leftright"][20], -22)
        self.assertEqual(targets["leftright"][20], 18)
        self.assertEqual(targets["updown"][20], 22)
        self.assertEqual(targets["upper"][20], -7)
        for key in checks.FINGERS:
            self.assertEqual(targets[key][24], self.config["fingers"][key][1])
        self.assertEqual(self.q[20, 2], 22)

    def test_rehearsal_captures_pose_bytes_and_disables(self):
        _, targets = checks.convert(self.trace, self.config)
        plan = checks.project(self.phases, targets)
        output = rehearse(plan, self.config["taught"], self.config["pwm"])
        self.assertIsNone(output["error"])
        self.assertEqual([x["op"] for x in output["requests"]],
                         ["enable_motion", *(["pose"] * 9), "disable_motion"])
        frames = output["target_frames"]
        self.assertEqual(len(frames), 9)
        lower = {item["axis"]: item for item in frames[2]["targets"]}
        self.assertEqual(lower["elbow"]["can_id"], "0x240")
        for axis, value in (("elbow", -35), ("leftright", -18), ("updown", 22), ("upper", 7)):
            self.assertEqual(struct.unpack("<ff", bytes.fromhex(lower[axis]["data_hex"])), (value, 1))
        self.assertEqual(struct.unpack("<ff", bytes.fromhex(lower["wrist"]["data_hex"])), (75, 15))

    def test_taught_range_and_hand_pwm_block_before_enable(self):
        _, targets = checks.convert(self.trace, self.config)
        plan = checks.project(self.phases, targets)
        for key, bounds in (("updown", [-10, 10]), ("thumb", [1750, 2000])):
            limits = {**self.config["taught"], key: bounds}
            result = rehearse(plan, limits, self.config["pwm"])
            self.assertTrue(result["error"])
            self.assertFalse(result["requests"])

    def test_240_hz_audit_finds_intermediate_violation_and_keeps_signs(self):
        self.q[1, 0] = 93
        path = self.out / "test.npz"
        np.savez(path, **self.trace)
        report = checks.audit(path, out=self.out)
        issues = report["axes"]["elbow"]["issues"]
        self.assertTrue(any("Motor / taught range" in text for text in issues))
        self.assertTrue(any("Speed" in text for text in issues))
        self.assertEqual(report["axes"]["elbow"]["max_deg"], 93)
        self.assertTrue(report["example"])
        self.assertFalse(report["hardware_enabled"])
        self.assertNotIn("waypoints", report)
        self.assertEqual(len((self.out / "motor-path.csv").read_text().splitlines()), len(self.q) + 1)

    def test_bad_trace_and_old_preview_rejected(self):
        path = self.out / "test.npz"
        np.savez(path, trajectory=self.trace["trajectory"])
        with self.assertRaises(ValueError):
            checks.read_trace(path)
        np.savez(path, **{**self.trace, "lab_geometry": [34, 30]})
        with self.assertRaisesRegex(ValueError, "Lab dimensions"):
            checks.read_trace(path)
        self.q[2, 1] = np.nan
        np.savez(path, **self.trace)
        with self.assertRaises(ValueError):
            checks.read_trace(path)

    def test_bundle_uses_native_map_and_local_profile_only(self):
        path = self.out / "calibration.json"
        (self.out / "map.json").write_text(json.dumps(self.config["mapping"]))
        config = {**self.config, "mapping": "map.json", "host": "test", "channel": "offline"}
        del config["taught"]
        path.write_text(json.dumps(config))
        with patch.object(checks, "load_profile", return_value=self.config["taught"]) as loader:
            self.assertEqual(checks.calibration(path)["mapping"], self.config["mapping"])
            loader.assert_called_once_with("test", "offline")
        config["pwm"]["thumb"] = [1900, 1900]
        path.write_text(json.dumps(config))
        with (patch.object(checks, "load_profile", return_value=self.config["taught"]),
              self.assertRaises(ValueError)):
            checks.calibration(path)

    def test_feedback_is_signed_fresh_and_separate(self):
        readings = dict(elbow=({"angle": -40}, 10), updown=({"angle": 35}, 10),
                        leftright=({"angle": -20}, 10), upper=({"angle": 6}, 10),
                        wrist=({"pulse": 1500, "lower": 500, "upper": 2500}, 10))
        mapping = self.config["mapping"]
        self.assertEqual(feedback_estimates(readings, mapping, 10.1), dict(
            elbow_x=40, shoulder_y=40, shoulder_z=-20, shoulder_x=-6, wrist_rotation=70))
        for now in (9, 11.5):
            self.assertFalse(feedback_estimates(readings, mapping, now))
        readings["wrist"][0]["pulse"] = 4000
        readings["elbow"][0]["angle"] = float("nan")
        self.assertEqual(len(feedback_estimates(readings, mapping, 10.1)), 3)

    def test_optional_video_anchors(self):
        times, indices = time_map(self.phases, 1, 5, (2, 4), fps=10)
        self.assertEqual(len(times), 40)
        self.assertEqual(indices[10], 32)
        self.assertEqual(indices[30], 35)
        self.assertTrue(np.all(np.diff(indices) >= 0))
        with self.assertRaises(ValueError):
            time_map(self.phases, 1, 5, (3, 5.1))

    def test_replay_allows_one_pre_carry_retry_only(self):
        phases = checks.PHASES
        hold = phases.index("hold")
        retry = ("reopen", "retarget")
        for extra in (1, 2):
            prefix = phases[:hold + extra]
            self.assertTrue(checks.valid_phases(np.repeat(prefix + retry + phases[hold:], 3)))
        for sequence in (phases[:hold] + retry + phases[hold:], phases + retry,
                         phases[:hold + 3] + retry + phases[hold:],
                         phases[:hold + 1] + retry + ("hold",) + retry + phases[hold:]):
            self.assertFalse(checks.valid_phases(np.array(sequence)))

    def test_trials_are_paired_and_seeded(self):
        jobs = list(cases(3))
        self.assertEqual(len(jobs), 51)
        self.assertEqual(jobs, list(cases(3)))
        self.assertNotEqual(jobs[-1], list(cases(3, 12))[-1])
        self.assertEqual(jobs[-2].bias_deg, jobs[-1].bias_deg)
        self.assertFalse(jobs[-2].recenter)
        self.assertTrue(jobs[-1].recenter)
        with self.assertRaises(ValueError):
            sweep(workers=0, out=self.out)

    def test_trial_cancel_keeps_previous_results(self):
        from threading import Event

        stop = Event()
        stop.set()
        result = self.out / "trials.csv"
        result.write_text("completed")
        with self.assertRaises(InterruptedError):
            sweep(workers=1, cancel=stop, out=self.out)
        self.assertEqual(result.read_text(), "completed")

    def test_generated_preview_requires_matching_result_and_layout(self):
        path = self.out / "preview.npz"
        np.savez(path, **self.trace)
        with self.assertRaisesRegex(ValueError, "Missing"):
            checks.read_trace(path)
        result = self.out / "result.json"
        summary = dict(passed=True, preview_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                       table_cm=[60, 60, 72, 32], lab_geometry=checks.LAB_GEOMETRY)
        result.write_text(json.dumps(summary))
        with self.assertRaisesRegex(ValueError, "layouts differ"):
            checks.read_trace(path)
        summary["table_cm"] = self.trace["table"]
        result.write_text(json.dumps(summary))
        np.testing.assert_array_equal(checks.read_trace(path)["commands"], self.q)

    def test_stale_success_does_not_authorize_another_trace(self):
        path = self.out / "preview.npz"
        np.savez(path, **self.trace)
        (self.out / "result.json").write_text(json.dumps({"passed": True, "preview_sha256": "wrong"}))
        with self.assertRaises(ValueError):
            checks.read_trace(path)
