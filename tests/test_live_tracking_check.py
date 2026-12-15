# Majd
"""Verify that tracking diagnostics keep commands and measured references separate."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from aurora.sensors.live_input import LiveFusionSnapshot
from aurora.simulation.interactive.settings import parse_args
from aurora.simulation.interactive.tracking_check import STAGES, TrackingCheck


class TrackingCheckTests(unittest.TestCase):
    def test_check_does_not_run_in_keyboard_or_replay_modes(self):
        destination = ["--tracking-check", "reports/run1"]
        for mode in ([], ["--replay", "trial.json", "--depth"], ["--control", "camera-imu"]):
            with self.subTest(mode=mode), self.assertRaises(SystemExit):
                parse_args([*mode, *destination])
        args = parse_args(["--control", "camera-imu", "--depth", *destination])
        self.assertEqual(args.tracking_check, Path("reports/run1"))

    def test_report_separates_reference_target_command_and_simulated_angle(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "check"
            check = TrackingCheck(
                path, mode="dynamic", grip_source="emg", camera_weight=0.25, side="left"
            )
            check.start(1)
            snapshot = LiveFusionSnapshot(
                {"elbow_flexion": 92},
                {},
                True,
                True,
                "Live",
                robot_targets={"elbow_x": 60},
                body_reference="camera_trunk",
            )
            check.sample(1.0, snapshot, True, {"elbow_x": 53}, {"elbow_x": 50}, 0)
            snapshot.angles["elbow_flexion"] = 96
            check.sample(1.1, snapshot, True, {"elbow_x": 55}, {"elbow_x": 50}, 0)
            check.advance()
            with self.assertRaises(ValueError):
                check.mark(90, 1.15)
            check.sample(1.2, snapshot, True, {"elbow_x": 56}, {"elbow_x": 54}, 0)
            check.mark(93, 1.24)
            check.sample(1.3, snapshot, False, {"elbow_x": 56}, {}, 0)
            with self.assertRaises(ValueError):
                check.mark(93, 1.34)
            self.assertTrue(check.close())
            self.assertFalse(check.close())

            report = json.loads((path / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(report["status"], "partial")
            self.assertEqual(report["independent_reference_marks"][0]["signed_error_deg"], 3)
            self.assertEqual(report["stages"][0]["joints"]["elbow_flexion"]["still_std_deg"], 2)
            elbow = report["stages"][1]["joints"]["elbow_flexion"]
            self.assertEqual(elbow["target_at_limit_samples"], 1)
            self.assertEqual(elbow["target_to_simulated_mae_deg"], 6)
            self.assertEqual(elbow["command_to_simulated_mae_deg"], 2)
            with (path / "tracking.csv").open(newline="", encoding="utf-8") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(rows[-2]["human_deg_elbow_x"], "96")
            self.assertEqual(rows[-1]["human_deg_elbow_x"], "")
            self.assertEqual(rows[-1]["simulated_deg_elbow_x"], "")

    def test_all_five_grip_steps_finish_with_a_complete_report(self):
        with tempfile.TemporaryDirectory() as temporary:
            check = TrackingCheck(
                Path(temporary) / "check",
                mode="kinematic",
                grip_source="camera",
                camera_weight=0.25,
                side="left",
            )
            snapshot = LiveFusionSnapshot(
                {}, {}, True, False, "Live", hand_curl=0.7, grip_source="camera"
            )
            check.start(1)
            for n in range(len(STAGES)):
                check.sample(float(n + 1), snapshot, True, {}, {}, 0.6)
                check.advance()
            self.assertEqual(check.status, "complete")
            self.assertEqual(
                [(step["phase"], step["grip_target_range"]) for step in check.results[-5:]],
                [(f"grip_{cycle}", [0.7, 0.7]) for cycle in range(1, 6)],
            )
