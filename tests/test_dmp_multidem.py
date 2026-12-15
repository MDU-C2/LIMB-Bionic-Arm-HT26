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
from aurora.simulation.dmp.dmp import fit
from aurora.simulation.dmp.multidem import (
    CHANNELS,
    Demonstration,
    _dtw_align,
    adapt_direct_playback,
    inspect_processed_archive,
    participant_split,
)
from aurora.simulation.dmp.multidem_playback import run_playback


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
            self.assertEqual({split[demo.participant] for demo in demos if demo.participant == participant}, {split[participant]})


class MultiDemoTrainingTests(unittest.TestCase):
    def test_gui_model_selection_builds_the_trained_playback_command(self):
        model = Path("artifacts/dmp_multidem/model.npz")
        arguments = arguments_for(
            "multidem_dmp_play",
            {
                "model": str(model),
                "method": "multi",
                "speed": 0.75,
                "loop": False,
                "headless": True,
            },
        )
        self.assertEqual(
            arguments,
            ["--model", str(model.resolve()), "--method", "multi", "--speed", "0.75", "--headless"],
        )
        with self.assertRaisesRegex(ValueError, "headless"):
            arguments_for(
                "multidem_dmp_play",
                {"model": str(model), "loop": True, "headless": True},
            )

    def test_dtw_alignment_reduces_phase_shift_without_averaging_demos(self):
        phase = np.linspace(0.0, 1.0, 61)
        reference = np.column_stack([np.sin(np.pi * phase)] * 4)
        shifted_phase = np.clip((phase - 0.18) / 0.82, 0.0, 1.0)
        shifted = np.column_stack([np.sin(np.pi * shifted_phase)] * 4)
        scale = np.ones(4)

        aligned = _dtw_align(shifted, reference, scale)

        self.assertLess(np.mean((aligned - reference) ** 2), np.mean((shifted - reference) ** 2))
        np.testing.assert_array_equal(aligned[0], shifted[0])
        np.testing.assert_array_equal(aligned[-1], shifted[-1])

    def test_every_training_demo_changes_regularized_multi_demo_weights(self):
        phase = np.linspace(0.0, 1.0, 101)
        first = np.column_stack(
            [0.2 * np.sin(np.pi * phase) + (index + 1) * 0.1 * phase for index in range(4)]
        )
        second = first + np.column_stack(
            [0.08 * np.sin(2 * np.pi * phase + index / 3) for index in range(4)]
        )
        one = fit(
            [first], 2.0, 0.02, 15, 4.0, 25.0, 6.25, ridge_lambda=1e-4, derivative_method="gradient"
        )
        two = fit(
            [first, second],
            2.0,
            0.02,
            15,
            4.0,
            25.0,
            6.25,
            ridge_lambda=1e-4,
            derivative_method="gradient",
        )
        self.assertGreater(float(np.max(np.abs(one.weights - two.weights))), 1e-5)

    def test_direct_playback_preserves_shape_and_matches_target_endpoints(self):
        phase = np.linspace(0.0, 1.0, 51)
        reference = np.column_stack([np.sin(2 * np.pi * phase + index) for index in range(4)])
        target = reference.copy()
        target[0] += 0.3
        target[-1] -= 0.2

        adapted = adapt_direct_playback(reference, target)

        np.testing.assert_allclose(adapted[0], target[0])
        np.testing.assert_allclose(adapted[-1], target[-1])
        self.assertTrue(np.all(np.isfinite(adapted)))

    def test_saved_multi_model_runs_once_in_headless_pybullet(self):
        phase = np.linspace(0.0, 1.0, 51)
        demo = np.column_stack(
            (
                np.radians(30 + 25 * phase),
                np.radians(20 + 20 * phase),
                np.radians(5 + 10 * phase),
                np.radians(-10 + 15 * phase),
            )
        )
        model = fit(
            [demo], 2.0, 0.04, 15, 4.0, 25.0, 6.25, ridge_lambda=1e-4, derivative_method="gradient"
        )
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "model.npz"
            np.savez_compressed(
                path,
                multi_weights=model.weights,
                single_weights=model.weights,
                centers=model.centers,
                widths=model.widths,
                direct_reference_rad=demo,
                default_start_rad=demo[0],
                default_goal_rad=demo[-1],
                channels=np.asarray(CHANNELS),
                tau=np.asarray(2.0),
                alpha_canonical=np.asarray(4.0),
                alpha_transformation=np.asarray(25.0),
                beta_transformation=np.asarray(6.25),
                selected_basis=np.asarray(15),
                sample_count=np.asarray(51),
            )
            result = run_playback(path, method="multi", headless=True)
        self.assertTrue(result.completed)
        self.assertEqual(result.samples, 51)


if __name__ == "__main__":
    unittest.main()
