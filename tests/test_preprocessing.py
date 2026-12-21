# Jonas Gerne, Majd
"""Regression tests for camera reference tracking and shared timestamps."""

from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path

from aurora.preprocessing.filters import EMGProcessor, IMUProcessor
from aurora.preprocessing.main import _first_window, process_emg, save_event_streams
from aurora.preprocessing.reconstruct_timestamps import (
    ble_timestamp_diagnostics,
    common_sample_window_ns,
    describe_timestamps,
    fusion_duration_ns,
    get_trial_start,
    plot_samples,
)
from aurora.preprocessing.sensor_state import CameraState, EMGState, HandPoseState, IMUState
from aurora.preprocessing.validate_preprocessing import (
    diagnose_pose,
    load_records,
    read_hardware_test,
)
from aurora.preprocessing.vision import VisionConfig, VisionProcessor, elbow_flexion_deg


def recording(z_values, *, times=None, side="left"):
    if times is None:
        times = [120_000_000 * i for i in range(len(z_values))]
    poses, observations = [], []
    for i, (stamp, z_value) in enumerate(zip(times, z_values, strict=True)):
        points = {
            f"{side}_elbow": [0.2, 0.01 * i, -1.0],
            f"{side}_wrist": [0.35, 0.015 * i, -1.0],
        }
        if z_value is not None:
            points[f"{side}_shoulder"] = [0, 0, z_value]
        poses.append(
            {
                "host_monotonic_ns": stamp,
                "keypoints_camera_m": points,
                "angles_deg": {"elbow_flexion": i},
            }
        )
        observations.append(
            {
                "host_monotonic_ns": stamp,
                "pose_landmarks": [[0, 0, 0, 1]] * 17,
                "depth_valid": True,
                "arm_visible": True,
            }
        )
    return {"data": poses, "observations": observations, "side": side}


class ShoulderTests(unittest.TestCase):
    def process(self, mode, payload, **config):
        processor = VisionProcessor(VisionConfig(shoulder_mode=mode, **config))
        return processor, processor.process_recording(payload)

    def test_reference_rejects_jumps_and_preserves_distal_points(self):
        payload = recording([-1.0, -1.02, -0.98, -1.42, -1.03, -1.21, -1.22, -1.23, -1.01, None])
        _, baseline = self.process("original", payload, shoulder_reference_window_s=0.5)
        reference, limited = self.process("limited", payload, shoulder_reference_window_s=0.5)
        _, fixed = self.process("fixed", payload, shoulder_reference_window_s=0.5)
        self.assertEqual(reference.shoulder_reference, (0.0, 0.0, -1.01))
        self.assertEqual(limited[3].arm.shoulder_raw, (0, 0, -1.42))
        self.assertTrue(limited[3].arm.shoulder_rejected and limited[3].arm.shoulder_substituted)
        self.assertFalse(limited[3].arm.shoulder_persistent_deviation)
        self.assertTrue(limited[7].arm.shoulder_persistent_deviation)
        self.assertFalse(limited[8].arm.shoulder_substituted)
        self.assertFalse(limited[9].arm.shoulder_measurement_valid)
        self.assertTrue(limited[9].arm.shoulder_substituted)
        self.assertTrue(all(s.arm.shoulder == reference.shoulder_reference for s in fixed))
        self.assertTrue(all(s.arm.shoulder_substituted for s in fixed))
        for mode in (limited, fixed):
            self.assertEqual([s.arm.elbow for s in baseline], [s.arm.elbow for s in mode])
            self.assertEqual([s.arm.wrist for s in baseline], [s.arm.wrist for s in mode])
        self.assertFalse(baseline[3].arm.shoulder_substituted)
        self.assertIsNone(baseline[3].arm.shoulder)

    def test_unstable_calibration_falls_back_to_original(self):
        payload = recording([-1.0, -1.10, -1.20, -1.16], side="right")
        _, fixed = self.process("fixed", payload, shoulder_max_displacement_m=0.05)
        self.assertIsNone(fixed[0].arm.shoulder_reference)
        self.assertTrue(fixed[0].arm.valid)
        self.assertFalse(fixed[0].arm.shoulder_substituted)

    def test_default_shoulder_output_cannot_leave_five_centimetre_radius(self):
        config = VisionConfig(shoulder_reference_window_s=0.3)
        self.assertEqual(config.shoulder_mode, "limited")
        self.assertEqual(config.shoulder_max_displacement_m, 0.05)
        payload = recording([-1.0, -1.0, -1.0, -1.04, -1.051, -0.75])
        states = VisionProcessor(config).process_recording(payload)
        self.assertFalse(states[3].arm.shoulder_substituted)
        self.assertTrue(states[4].arm.shoulder_substituted)
        self.assertTrue(states[5].arm.shoulder_substituted)
        for state in states:
            self.assertLessEqual(math.dist(state.arm.shoulder, state.arm.shoulder_reference), 0.05)
        self.assertEqual(
            VisionConfig(shoulder_max_displacement_m=0.10).shoulder_max_displacement_m, 0.10
        )
        with self.assertRaisesRegex(ValueError, "cannot exceed"):
            VisionConfig(shoulder_max_displacement_m=0.11)

    def test_unavailable_limited_reference_keeps_distal_measurements(self):
        payload = recording([-1.0, -1.30, -1.60, -1.90])
        _, states = self.process("limited", payload)
        self.assertTrue(all(state.arm.shoulder is None and not state.arm.valid for state in states))
        self.assertTrue(
            all(state.arm.elbow is not None and state.arm.wrist is not None for state in states)
        )
        self.assertEqual(states[0].arm.shoulder_raw, (0.0, 0.0, -1.0))

    def test_substitution_moves_smoothly_to_reference_and_updates_elbow_angle(self):
        payload = recording([-1.0, -1.0, -1.0, -1.04, -1.30, -1.31, -1.03])
        _, states = self.process("limited", payload, shoulder_reference_window_s=0.3)
        previous, rejected, again, recovered = (s.arm for s in states[3:])
        self.assertAlmostEqual(previous.shoulder[2], -1.008)
        self.assertAlmostEqual(rejected.shoulder[2], -1.0064)
        self.assertAlmostEqual(again.shoulder[2], -1.00512)
        self.assertEqual(rejected.shoulder_raw[2], -1.30)
        self.assertEqual(rejected.elbow_angle_raw, 4)
        self.assertEqual(rejected.elbow_angle_source, "substituted_shoulder")
        self.assertAlmostEqual(
            rejected.elbow_angle,
            elbow_flexion_deg(
                rejected.shoulder,
                rejected.elbow,
                rejected.wrist,
            ),
        )
        self.assertEqual(recovered.elbow_angle_source, "filtered_geometry")

    def test_elbow_flexion_from_geometry_needs_both_valid_segments(self):
        self.assertAlmostEqual(elbow_flexion_deg((0, 0, 0), (1, 0, 0), (1, 1, 0)), 90)
        self.assertAlmostEqual(elbow_flexion_deg((0, 0, 0), (1, 0, 0), (2, 0, 0)), 0)
        self.assertIsNone(elbow_flexion_deg((0, 0, 0), (0, 0, 0), (2, 0, 0)))
        payload = recording([-1.0, -1.0, -1.0, -1.30])
        del payload["data"][-1]["keypoints_camera_m"]["left_wrist"]
        _, states = self.process("limited", payload, shoulder_reference_window_s=0.3)
        self.assertTrue(states[-1].arm.shoulder_substituted)
        self.assertIsNone(states[-1].arm.elbow_angle)

    def test_persistent_near_boundary_motion_preserves_a_bounded_depth_change(self):
        readings = [-1.0, -1.0, -1.0, -1.06, -1.06, -1.06, -1.06, -1.25, -1.06]
        payload = recording(readings)
        _, states = self.process("limited", payload, shoulder_reference_window_s=0.3)
        self.assertEqual(
            [s.arm.shoulder_bounded for s in states],
            [False, False, False, False, False, True, True, False, False],
        )
        first = states[5].arm
        self.assertTrue(first.shoulder_rejected)
        self.assertFalse(first.shoulder_substituted)
        self.assertEqual(first.elbow_angle_source, "bounded_shoulder")
        self.assertAlmostEqual(first.shoulder[2], -1.005)
        self.assertTrue(states[7].arm.shoulder_substituted)
        self.assertTrue(
            all(math.dist(s.arm.shoulder, s.arm.shoulder_reference) <= 0.05 for s in states)
        )
        _, strict = self.process(
            "limited", payload, shoulder_reference_window_s=0.3, shoulder_boundary_tolerance_m=0
        )
        self.assertTrue(all(s.arm.shoulder == (0.0, 0.0, -1.0) for s in strict))

    def test_duplicates_are_reported_and_gap_breaks_persistence(self):
        payload = recording(
            [-1, -1, -1, -1.2, -1.2, -1.2, -1.2],
            times=[0, 100000000, 200000000, 350000000, 350000000, 1000000000, 1100000000],
        )
        processor, states = self.process("limited", payload, shoulder_reference_window_s=0.3)
        self.assertEqual(processor.recording_stats["pose_duplicates"], 1)
        self.assertEqual(processor.recording_stats["observation_duplicates"], 1)
        self.assertEqual(len(states), 6)
        self.assertTrue(states[-1].arm.shoulder_substituted)
        self.assertFalse(states[-1].arm.shoulder_persistent_deviation)


class HandTests(unittest.TestCase):
    def test_finger_velocity_uses_filtered_values_and_real_camera_intervals(self):
        readings = [20.0, 40.0, 10.0, None, 10.0, 20.0, 50.0]
        times = [value * 1_000_000 for value in (0, 100, 300, 400, 500, 600, 1300)]
        payload = recording([-1.0] * len(readings), times=times)
        fingers = ("index", "middle", "ring", "pinky")
        for observation, value in zip(payload["observations"], readings, strict=True):
            observation["hand_visible"] = value is not None
            observation["finger_curl_deg"] = (
                dict.fromkeys(fingers, value) if value is not None else {}
            )
        states = VisionProcessor().process_recording(payload)
        hands = [state.hand for state in states]
        self.assertAlmostEqual(hands[1].finger_curl_velocity["index"], 100.0)
        self.assertAlmostEqual(hands[2].finger_curl_velocity["index"], -50.0)
        self.assertAlmostEqual(hands[5].finger_curl_velocity["index"], 50.0)
        for index in (0, 3, 4, 6):
            self.assertEqual(hands[index].finger_curl_velocity, {})
        self.assertTrue(all(hand.grip_velocity is None for hand in hands))


class TimingTests(unittest.TestCase):
    def test_fusion_export_uses_one_origin_and_preserves_full_log(self):
        origin = 10_000_000_000
        with tempfile.TemporaryDirectory() as directory:
            trial = Path(directory)
            (trial / "trial.json").write_text(
                json.dumps({"protocol": {"recording_seconds": 8}}), encoding="utf-8"
            )
            results = {
                "trial": trial,
                "trial_start_ns": origin,
                "emg": [
                    EMGState(origin - 1_500_000_000, valid=True),
                    EMGState(origin + 1_000_000),
                    EMGState(origin + 100_000_000, valid=True),
                    EMGState(origin + 300_000_000, valid=True),
                ],
                "imu": {
                    0: [
                        IMUState(origin, valid=True),
                        IMUState(origin + 8_000_000_000, valid=True),
                        IMUState(origin + 8_010_000_000, valid=True),
                    ]
                },
                "camera": [
                    CameraState(origin + 20_000_000, hand=HandPoseState(tracking_valid=True))
                ],
            }
            metadata = save_event_streams(results, trial)
            fusion = [
                json.loads(line)
                for line in (trial / "fusion_events.jsonl").read_text().splitlines()
            ]
            full = [
                json.loads(line)
                for line in (trial / "preprocessing_events.jsonl").read_text().splitlines()
            ]
            self.assertEqual([event["time_s"] for event in fusion], [0, 0.001, 0.02, 0.1, 0.3, 8])
            self.assertEqual(
                [event["valid"] for event in fusion], [True, False, True, True, True, True]
            )
            self.assertEqual(
                [event["timestamp_ns"] for event in full[1:-1]],
                [event["timestamp_ns"] for event in fusion],
            )
            self.assertEqual(full[0]["timestamp_ns"], origin - 1_500_000_000)
            self.assertEqual(full[-1]["timestamp_ns"], origin + 8_010_000_000)
            self.assertEqual(metadata["window_s"], [0, 8])
            self.assertFalse(metadata["physical_sync_verified"])
            emg = metadata["streams"]["emg"]
            self.assertEqual((emg["first_valid_s"], emg["last_valid_s"]), (0.1, 0.3))
            self.assertEqual(emg["gaps_above_limit"], 1)
            self.assertEqual(metadata["streams"]["imu_sensor_1"]["valid_samples"], 0)

    def test_fusion_window_falls_back_to_recorded_duration(self):
        with tempfile.TemporaryDirectory() as directory:
            trial = Path(directory)
            self.assertEqual(fusion_duration_ns(trial, 100, 220), (120, "last_recorded_sample"))
            (trial / "trial.json").write_text(
                '{"recording_ended_host_monotonic_ns": 200}', encoding="utf-8"
            )
            self.assertEqual(
                fusion_duration_ns(trial, 100, 220), (100, "recording_ended_host_monotonic_ns")
            )

    def test_preview_uses_latest_valid_start_and_earliest_valid_end(self):
        emg = [EMGState(t, valid=True) for t in (10, 30, 50)]
        imu0 = [IMUState(15), *(IMUState(t, valid=True) for t in (20, 40, 60))]
        imu1 = [IMUState(t, valid=True) for t in (18, 30, 48)] + [IMUState(65)]
        self.assertEqual(common_sample_window_ns(emg, imu0, imu1), (20, 48))
        self.assertIsNone(common_sample_window_ns(emg, []))
        self.assertIsNone(common_sample_window_ns(emg, [IMUState(70, valid=True)]))

    def test_preview_crops_without_interpolating_or_shifting_each_signal(self):
        class Axis:
            def plot(self, x, y):
                return x, y

        x, y = plot_samples(
            Axis(),
            [-0.1, 0.01, 0.02, 0.12, 0.21],
            [0, 1, 2, 3, 4],
            max_gap_s=0.05,
            window_s=(0, 0.2),
        )
        self.assertEqual(x, [0.01, 0.02, 0.12, 0.12])
        self.assertEqual(y[:2], [1, 2])
        self.assertTrue(math.isnan(y[2]))
        self.assertEqual(y[-1], 3)

    def test_hardware_test_adapter_keeps_individual_imu_timestamps_and_units(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "legacy.csv"
            columns = ["timestamp_us", "emg_raw"]
            for prefix in ("imu1", "imu2"):
                columns += [
                    f"{prefix}_{name}"
                    for name in ("timestamp_us", "ax", "ay", "az", "gx", "gy", "gz")
                ]
            data = [1250, 2048, 1180, 5, 0, 1000, 0, 2500, 0, 1200, 0, 0, 990, 0, 0, 3000]
            path.write_text(";".join(columns) + "\n" + ";".join(map(str, data)), encoding="utf-8")
            emg = read_hardware_test(path, "emg")
            imu = read_hardware_test(path, "imu")
            self.assertEqual(emg[0]["synced_host_monotonic_ns"], "1250000")
            self.assertEqual(
                [row["synced_host_monotonic_ns"] for row in imu], ["1180000", "1200000"]
            )
            self.assertEqual(imu[0]["accel_z"], 1.0)
            self.assertEqual(imu[0]["gyro_y"], 2.5)
            self.assertEqual(imu[1]["gyro_z"], 3.0)

    def test_calibration_window_ignores_duplicates_and_late_clock_rollback(self):
        stamps = [10, 10, 8, 250_000_000, 500_000_010, 20]
        rows = [{"synced_host_monotonic_ns": str(stamp)} for stamp in stamps]
        selected = _first_window(rows, 0.5)
        self.assertEqual(selected, [rows[0], rows[3]])

    def test_rejecting_backwards_emg_leaves_filter_clock_intact(self):
        p = EMGProcessor()
        p.calibrate([0])
        p.update(1_000_000, 10)
        state = p.update(1_250_000, 20)
        self.assertFalse(p.update(750_000, 90).valid)
        self.assertFalse(p.update(1_250_000, 90).valid)
        next_state = p.update(1_500_000, 20)
        self.assertTrue(next_state.valid)
        self.assertGreater(next_state.activity, state.activity)
        self.assertLess(next_state.activity, 11)
        self.assertFalse(p.update(7_500_000, 90).valid)
        self.assertEqual(p.update(7_750_000, 5).activity, 5)

    def test_original_timestamp_is_preserved_in_state(self):
        states = process_emg(
            [
                {
                    "synced_host_monotonic_ns": "1000",
                    "value": "1100",
                    "original_synced_host_monotonic_ns": "900",
                }
            ]
        )
        self.assertEqual(states[0].timestamp_ns, 1000)
        self.assertEqual(states[0].original_timestamp_ns, 900)

    def test_device_time_can_advance_across_a_host_clock_reversal(self):
        rows = [
            {
                "device_time": "1000",
                "synced_host_monotonic_ns": "10000",
                "connection_generation": "1",
            },
            {
                "device_time": "1250",
                "synced_host_monotonic_ns": "9500",
                "connection_generation": "1",
            },
            {
                "device_time": "10",
                "synced_host_monotonic_ns": "11000",
                "connection_generation": "2",
            },
        ]
        result = ble_timestamp_diagnostics(rows, 10000, 0.005)
        self.assertEqual(result["out_of_order"], 1)
        self.assertEqual(result["nonincreasing_host_with_increasing_device"], 1)

    def test_common_start_and_conflicting_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            trial = Path(directory)
            (trial / "trial.json").write_text(json.dumps({"trial_started_host_monotonic_ns": 10}))
            self.assertEqual(get_trial_start(trial), 10)
            (trial / "ble").mkdir()
            (trial / "ble" / "meta.json").write_text(
                json.dumps({"trial_started_host_monotonic_ns": 11})
            )
            with self.assertRaisesRegex(ValueError, "Conflicting trial start"):
                get_trial_start(trial)

    def test_timing_and_plotting_expose_gaps_without_rebasing(self):
        result = describe_timestamps([100, 100, 90, 200, 1_000_000_000], 110, 0.2)
        self.assertEqual(result["duplicates"], 1)
        self.assertEqual(result["out_of_order"], 1)
        self.assertEqual(result["gaps_above_limit"], 1)
        self.assertLess(result["first_s"], 0)

        class Axis:
            def plot(self, x, y):
                return x, y

        x, y = plot_samples(Axis(), [-0.01, 0.01, 0.01, 1.0], [1, 2, 20, 3], max_gap_s=0.2)
        self.assertEqual(x, [-0.01, 0.01, 1.0, 1.0])
        self.assertTrue(math.isnan(y[2]))
        self.assertEqual(y[-1], 3)


class OrientationTests(unittest.TestCase):
    def setUp(self):
        self.processor = IMUProcessor()
        self.processor.calibrate([(0.0, 0.0, 0.0)] * 50)

    def test_stationary_upright(self):
        for sample in range(200):
            state = self.processor.update(sample * 10_000_000, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
        self.assertTrue(state.orientation_valid)
        self.assertIsNotNone(state.orientation_quat)
        self.assertAlmostEqual(state.orientation_quat[0], 1.0, delta=0.01)

    def test_known_ninety_degree_rotation(self):
        for sample in range(101):
            state = self.processor.update(sample * 10_000_000, (0.0, 0.0, 1.0), (0.0, 0.0, 90.0))
        self.assertTrue(state.orientation_valid)
        self.assertIsNotNone(state.orientation_quat)
        w, x, y, z = state.orientation_quat
        yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        self.assertAlmostEqual(yaw, 90.0, delta=1.0)

    def test_upside_down_initialization(self):
        state = self.processor.update(0, (0.0, 0.0, -1.0), (0.0, 0.0, 0.0))
        self.assertTrue(state.orientation_valid)
        self.assertIsNotNone(state.orientation_quat)


class ValidationInputTests(unittest.TestCase):
    def test_camera_diagnostics_support_pose_data_and_legacy_observations(self):
        metric_frame = {"keypoints_camera_m": {"left_shoulder": [0, 0, -1]}}
        observation = {"pose_landmarks": []}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "pose.json"
            for payload in (
                {"data": [metric_frame], "observations": [observation]},
                {"data": [observation], "observations": [metric_frame]},
            ):
                path.write_text(json.dumps(payload), encoding="utf-8")
                self.assertEqual(load_records(path), [metric_frame])
            path.write_text(
                "\n".join(map(json.dumps, [metric_frame, observation])), encoding="utf-8"
            )
            self.assertEqual(load_records(path), [metric_frame, observation])

    def test_camera_diagnostics_select_the_side_with_complete_points(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "pose.json"
            path.write_text(json.dumps(recording([-1.0, -1.02], side="left")), encoding="utf-8")
            output = path.with_suffix(".png")
            diagnose_pose(path, output=output)
            self.assertTrue(output.is_file())


if __name__ == "__main__":
    unittest.main()
