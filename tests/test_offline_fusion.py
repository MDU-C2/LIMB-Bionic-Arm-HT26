# Majd
"""Exercise the desktop arguments and the actual preprocessing, playback and V11 formats."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from aurora.gui.tool_catalog import arguments_for
from aurora.preprocessing.fusion.grip import FINGERS
from aurora.preprocessing.fusion.run import main, run
from aurora.preprocessing.main import save_event_streams, save_states_csv
from aurora.preprocessing.sensor_state import (
    ArmPoseState,
    CameraState,
    EMGState,
    HandPoseState,
    IMUState,
)
from aurora.simulation.dmp.trajectory_io import load_dmp_trajectory
from aurora.simulation.dmp.v11_data import inspect_processed_archive
from aurora.simulation.pose_mapping import CameraArmMapper


class OfflineFusionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source = self.root / "processed"
        self.source.mkdir()
        self.output = self.root / "analysis"
        (self.source / "summary.json").write_text(
            json.dumps({"subject": "S010", "trial": "T001_demo"})
        )
        self.data = {
            "trial": self.source,
            "trial_start_ns": 0,
            "emg": [],
            "imu": {0: [], 1: []},
            "camera": [],
        }
        for i in range(41):
            stamp = i * 40_000_000
            for samples in self.data["imu"].values():
                samples.append(
                    IMUState(
                        stamp,
                        accel=(0.0, 0.0, 1.0),
                        gyro=(0.0, 0.0, 0.0),
                        orientation_quat=(1.0, 0.0, 0.0, 0.0),
                        orientation_valid=True,
                        valid=True,
                    )
                )
            self.data["emg"].append(EMGState(stamp, valid=True, activity=0.25))
            arm = ArmPoseState(
                shoulder=(0.0, 0.0, -1.0),
                elbow=(0.0, -0.3, -1.0),
                wrist=(0.2, -0.4, -0.9),
                elbow_angle=40 + i,
                shoulder_angles={
                    "shoulder_flexion": 30,
                    "shoulder_abduction": 0,
                    "shoulder_rotation_proxy": 0,
                },
                valid=True,
                shoulder_measurement_valid=True,
            )
            hand = HandPoseState(
                finger_curl=dict.fromkeys(FINGERS, 35.0),
                finger_curl_velocity=dict.fromkeys(FINGERS, 1.0),
                tracking_valid=True,
            )
            self.data["camera"].append(CameraState(stamp, arm=arm, hand=hand))

    def export(self, analysis):
        save_event_streams(self.data, self.source)
        save_states_csv(self.source / "camera_processed.csv", self.data["camera"])
        for sensor, samples in self.data["imu"].items():
            save_states_csv(self.source / f"imu_sensor_{sensor}_processed.csv", samples)
        original = {p.name: p.read_bytes() for p in self.source.iterdir()}
        args = arguments_for(
            "offline_fusion",
            {"source": str(self.source), "output": str(self.output), "analysis": analysis},
        )
        main(args)
        self.assertEqual(original, {p.name: p.read_bytes() for p in self.source.iterdir()})
        return json.loads((self.output / "fusion_summary.json").read_text())

    def test_arm_exports_timed_playback_in_the_existing_camera_frame(self):
        summary = self.export("arm")
        self.assertGreater(summary["updates"]["imu"], 0)
        segment = self.output / summary["segments"][0]["playback"]
        angles, dt = load_dmp_trajectory(segment)
        self.assertAlmostEqual(dt * (len(angles) - 1), 1.6)
        expected = CameraArmMapper(fx=1, fy=1, cx=0, cy=0).calculate(
            [0, 0, 1], [0, 0.3, 1], [0.2 / 0.9, 0.4 / 0.9, 0.9]
        )
        np.testing.assert_allclose(angles[0], expected, atol=1e-6)

    def test_arm_does_not_interpolate_across_camera_dropout(self):
        del self.data["camera"][10:28]
        summary = self.export("arm")
        first, second = summary["segments"]
        self.assertLess(first["end_s"], second["start_s"])
        self.assertNotEqual(first["playback"], second["playback"])

    def test_v11_accepts_both_original_imu_streams_and_camera_observations(self):
        summary = self.export("filters")
        self.assertEqual(summary["v11"], "accepted")
        self.assertEqual(summary["imu_updates"], {"0": 40, "1": 40})
        demos, _ = inspect_processed_archive(self.output / "processed.zip")
        self.assertEqual(demos[0].participant, "S010")
        self.assertAlmostEqual(demos[0].trajectory_rad[-1, 0], np.radians(80))
        with (self.output / "fused_state.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertAlmostEqual(float(rows[0]["ekf_sensor0_position_mm_x"]), 200.0)
        self.assertAlmostEqual(float(rows[0]["complementary_sensor1_position_mm_y"]), -300.0)

    def test_missing_sensor_is_not_synthesized(self):
        del self.data["imu"][1]
        summary = self.export("filters")
        self.assertIn("both IMUs", summary["v11"])
        self.assertFalse((self.output / "processed.zip").exists())
        self.assertNotIn("ekf_sensor1", (self.output / "fused_state.csv").read_text())

    def test_grip_features_do_not_invent_predictions_without_model(self):
        summary = self.export("grip")
        self.assertGreater(summary["ready_sequences"], 0)
        with (self.output / "grip.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-1]["phase"], "")
        self.assertEqual(float(rows[-1]["emg_mean"]), 0.25)
        self.assertEqual(float(rows[-1]["curl_index"]), 35.0)

    def test_failed_analysis_does_not_publish_or_overwrite(self):
        with self.assertRaises(FileNotFoundError):
            run(self.source, self.output, "arm")
        self.assertFalse(self.output.exists())
        for output in (self.source / "new", self.root):
            with self.assertRaises(ValueError):
                run(self.source, output, "grip")

    def test_nonuniform_timed_demo_rejected_and_explicit_duration_preserved(self):
        for times in (np.arange(10) ** 2, np.arange(10) * 0.1):
            np.savez(
                self.source / "angles.npz",
                time_s=times,
                elbow_rad=np.zeros(10),
                shoulder_rad=np.zeros((10, 3)),
            )
            if times[-1] > 1:
                with self.assertRaisesRegex(ValueError, "uniform"):
                    load_dmp_trajectory(self.source)
            else:
                (self.source / "timing.json").write_text(json.dumps({"duration_seconds": 2.5}))
                q, dt = load_dmp_trajectory(self.source)
                self.assertAlmostEqual((len(q) - 1) * dt, 2.5)
