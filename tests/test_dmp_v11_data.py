# Christian, Majd
"""Multi-demonstration DMP dataset, alignment, training, and playback tests."""

from __future__ import annotations

import csv
import io
import json
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

from aurora.gui.tool_catalog import arguments_for
from aurora.simulation.dmp.dmp import _forcing_scale
from aurora.simulation.dmp.v11_data import (
    GRID,
    Demonstration,
    fit_reference,
    inspect_processed_archive,
    landmarks,
    participant_split,
    relative,
    rollout_reference,
    warp,
)


def _csv_text(fieldnames, rows):
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=fieldnames)
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def _write_processed_recording(archive_path: Path, participant="S01", session="T001_demo"):
    prefix = f"processed/{participant}/{session}/"
    timestamps = np.arange(25, dtype=np.int64) * 100_000_000 + 1_000_000_000
    fused = []
    for index, timestamp in enumerate(timestamps):
        phase = index / (len(timestamps) - 1)
        fused.append(
            {
                "timestamp_ns": int(timestamp),
                "time_s": phase * 2.4,
                "camera_arm_valid": "True",
                "camera_elbow_angle_deg": 30 + 40 * phase,
                "camera_shoulder_flexion_deg": 20 + 30 * phase,
                "camera_shoulder_abduction_deg": 5 + 15 * phase,
                "camera_shoulder_rotation_proxy_deg": -10 + 20 * phase,
            }
        )
    imu = [
        {
            "timestamp_ns": int(timestamp),
            "orientation_quat": json.dumps([1.0, 0.0, 0.0, 0.0]),
            "valid": "True",
            "orientation_valid": "True",
        }
        for timestamp in timestamps
    ]
    with zipfile.ZipFile(archive_path, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr(prefix + "summary.json", json.dumps({"subject": participant}))
        archive.writestr(prefix + "fused_state.csv", _csv_text(fused[0], fused))
        archive.writestr(prefix + "imu_sensor_0_processed.csv", _csv_text(imu[0], imu))
        archive.writestr(prefix + "imu_sensor_1_processed.csv", _csv_text(imu[0], imu))


class MultiDemoDatasetTests(unittest.TestCase):
    def test_processed_zip_is_read_only_and_missing_emg_is_not_a_rejection(self):
        with tempfile.TemporaryDirectory() as temporary:
            archive = Path(temporary) / "processed.zip"
            _write_processed_recording(archive)
            before = archive.read_bytes()

            demos, manifest = inspect_processed_archive(archive, sample_count=51)

            self.assertEqual(len(demos), 1)
            self.assertEqual(demos[0].trajectory_rad.shape, (51, 4))
            self.assertTrue(manifest[0].accepted)
            self.assertEqual(manifest[0].reason, "accepted")
            self.assertEqual(archive.read_bytes(), before)

    def test_participant_split_has_no_leakage_and_uses_every_demo(self):
        demos = []
        trajectory = np.linspace(np.zeros(4), np.ones(4), 31)
        for participant in range(8):
            for session in range(2):
                demos.append(
                    Demonstration(
                        f"S{participant:02d}",
                        f"T{session:03d}",
                        "fixture",
                        2.0,
                        trajectory,
                        31,
                        31,
                        31,
                        31,
                    )
                )
        split = participant_split(demos, seed=7)
        self.assertEqual(set(split.values()), {"train", "validation", "test"})
        self.assertEqual(set(split), {demo.participant for demo in demos})
        for participant in split:
            self.assertEqual(
                {split[demo.participant] for demo in demos if demo.participant == participant},
                {split[participant]},
            )


class CartesianMotion(unittest.TestCase):
    def test_alignment_preserves_endpoints(self):
        for x in (np.zeros((201, 3)), np.random.default_rng(42).normal(size=(201, 3))):
            bounds = landmarks(x)
            self.assertTrue(np.all(np.diff(bounds) > 0))
            target = np.arange(0, 201, 40)
            np.testing.assert_allclose(warp(x, bounds, target)[target], x[bounds])

    def test_translation_invariance(self):
        x = np.zeros((1, len(GRID), 3))
        x[0, :, 2] = GRID / 200
        np.testing.assert_allclose(relative(x), relative(x + 2), atol=1e-12)
        self.assertGreater(relative(x)[0, -1, 0], 0.95)


class ReferenceTests(unittest.TestCase):
    def test_absolute_forcing_scale_is_continuous_across_zero_and_sign_changes(self):
        displacement = np.asarray((-0.021, -0.019, 0.0, 0.019, 0.021))
        np.testing.assert_array_equal(_forcing_scale(displacement, "absolute"), np.ones(5))

    def test_one_global_dmp_has_no_phase_state_resets(self):
        phase = np.linspace(0.0, 1.0, 201)
        reference = np.column_stack(
            [
                0.3 * np.sin(np.pi * phase),
                0.2 * np.sin(2 * np.pi * phase),
                0.15 * np.sin(np.pi * phase) + 0.1 * phase,
                -0.1 * np.sin(2 * np.pi * phase),
            ]
        )
        model = fit_reference(reference, 8.0, 30, 1.0)
        position, velocity, acceleration = rollout_reference(model, reference)
        self.assertEqual(position.shape, (201, 4))
        self.assertTrue(np.all(np.isfinite(velocity)))
        self.assertTrue(np.all(np.isfinite(acceleration)))
        # A global rollout has one evolving state, including at the former phase indices.
        for boundary in (40, 80, 120, 160):
            self.assertLess(np.linalg.norm(velocity[boundary + 1] - velocity[boundary - 1]), 1.0)


class PlaybackCommandTests(unittest.TestCase):
    def test_v11_live_default(self):
        self.assertEqual(arguments_for("v11_play", {}), ["--live"])
        self.assertEqual(arguments_for("v11_play", {"live": False, "direct": True}), ["--direct"])
