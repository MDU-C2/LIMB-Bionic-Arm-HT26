"""Phase-specific cup-transfer DMP regression tests."""

from __future__ import annotations

import unittest

import numpy as np

from aurora.simulation.dmp.cup_transfer import (
    PHASES,
    TOTAL_SAMPLES,
    identify_phase_boundaries,
    phase_segments,
)
from aurora.simulation.dmp.multidem import Demonstration
from aurora.simulation.dmp.multidem_playback import (
    _MinimumJerkSpline,
    _constraint_safe_spline,
)
from aurora.simulation.interactive.scene import cup_transfer_positions
from aurora.simulation.model.joint_limits import DMP_JOINT_NAMES, HARDWARE_JOINT_LIMITS_DEG


class CupTransferPhaseTests(unittest.TestCase):
    def demo(self) -> Demonstration:
        phase = np.linspace(0.0, 1.0, TOTAL_SAMPLES)
        wrist = np.column_stack(
            (
                np.interp(phase, [0, .22, .30, .55, .63, 1], [0, .12, .12, -.10, -.10, 0]),
                np.interp(phase, [0, .22, .30, .55, .63, 1], [0, .02, .02, .15, .15, .04]),
                np.interp(phase, [0, .22, .30, .55, .63, 1], [0, -.05, -.05, .02, .02, 0]),
            )
        )
        joints = np.column_stack(
            [0.4 * np.sin(2 * np.pi * phase + offset) for offset in range(4)]
        )
        return Demonstration("S01", "T001", "fixture", 8.0, joints, 50, 50, 100, 100, wrist)

    def test_wrist_dwell_segmentation_is_ordered_and_keeps_all_five_phases(self):
        demo = self.demo()
        boundaries = identify_phase_boundaries(demo)
        segments, repeated = phase_segments(demo)

        self.assertEqual(len(boundaries), len(PHASES) + 1)
        self.assertTrue(np.all(np.diff(boundaries) >= 2))
        np.testing.assert_array_equal(boundaries, repeated)
        self.assertEqual([segment.shape for segment in segments], [(41, 4)] * len(PHASES))

    def test_scene_positions_remain_the_existing_cup_and_target_geometry(self):
        cup, target = cup_transfer_positions()
        self.assertEqual(cup, [-0.2, 0.6, 0.477])
        self.assertEqual(target, [0.04, 0.48, 0.477])

    def test_phase_playback_is_position_and_velocity_continuous_and_constraint_safe(self):
        timestamps = np.linspace(0.0, 0.4, 5)
        trajectory = np.radians(
            np.asarray(
                [
                    [20, 30, 10, 0],
                    [40, 45, 25, 30],
                    [25, 35, 15, 5],
                    [50, 50, 35, -30],
                    [30, 40, 20, 0],
                ],
                dtype=float,
            )
        )
        velocity = np.zeros_like(trajectory)
        boundaries = np.asarray((0, 2, 4))

        spline, safe_time, scales = _constraint_safe_spline(
            trajectory, timestamps, velocity, boundaries
        )

        self.assertTrue(np.all(scales > 1.0))
        np.testing.assert_allclose(spline(safe_time), trajectory, atol=1e-12)
        for boundary in boundaries:
            np.testing.assert_allclose(
                spline(safe_time[boundary]), trajectory[boundary], atol=1e-12
            )
            np.testing.assert_allclose(spline(safe_time[boundary], 1), 0.0, atol=1e-12)
        probe = np.linspace(0.0, safe_time[-1], 5001)
        speed = np.abs(np.degrees(spline(probe, 1)))
        acceleration = np.abs(np.degrees(spline(probe, 2)))
        for column, name in enumerate(DMP_JOINT_NAMES):
            limit = HARDWARE_JOINT_LIMITS_DEG[name]
            self.assertLessEqual(
                float(np.max(speed[:, column])),
                max(limit.speed_positive, limit.speed_negative) + 1e-6,
            )
            self.assertLessEqual(
                float(np.max(acceleration[:, column])),
                float(limit.acceleration) + 1e-6,
            )

    def test_continuous_phase_model_keeps_nonzero_boundary_velocity(self):
        timestamps = np.linspace(0.0, 0.8, 9)
        trajectory = np.radians(
            np.asarray([[20 + 2 * index, 30, 10, 0] for index in range(9)], dtype=float)
        )
        velocity = np.gradient(trajectory, timestamps, axis=0)
        velocity[[0, -1]] = 0.0
        boundaries = np.asarray((0, 4, 8))

        spline, safe_time, _ = _constraint_safe_spline(
            trajectory,
            timestamps,
            velocity,
            boundaries,
            preserve_phase_velocity=True,
        )

        self.assertGreater(abs(float(spline(safe_time[4], 1)[0])), 1e-6)
        np.testing.assert_allclose(spline(safe_time), trajectory, atol=1e-12)

    def test_adaptive_time_scaling_preserves_dmp_knots_and_limits(self):
        timestamps = np.linspace(0.0, 0.8, 9)
        trajectory = np.radians(
            np.asarray([[20 + 8 * index, 30, 10, 0] for index in range(9)], dtype=float)
        )
        velocity = np.gradient(trajectory, timestamps, axis=0)
        boundaries = np.asarray((0, 4, 8))

        spline, safe_time, _ = _constraint_safe_spline(
            trajectory,
            timestamps,
            velocity,
            boundaries,
            adaptive_time_scaling=True,
        )

        np.testing.assert_allclose(spline(safe_time), trajectory, atol=1e-12)
        probe = np.linspace(0.0, safe_time[-1], 5001)
        speed = np.abs(np.degrees(spline(probe, 1)))
        acceleration = np.abs(np.degrees(spline(probe, 2)))
        for column, name in enumerate(DMP_JOINT_NAMES):
            limit = HARDWARE_JOINT_LIMITS_DEG[name]
            self.assertLessEqual(
                float(np.max(speed[:, column])),
                max(limit.speed_positive, limit.speed_negative) + 1e-5,
            )
            self.assertLessEqual(
                float(np.max(acceleration[:, column])),
                float(limit.acceleration) + 1e-5,
            )

    def test_minimum_jerk_phase_joins_are_position_velocity_and_acceleration_continuous(self):
        times = np.asarray((0.0, 1.2, 2.8, 4.0))
        waypoints = np.radians(
            np.asarray(
                (
                    (20.0, 30.0, 10.0, -10.0),
                    (35.0, 40.0, 20.0, -25.0),
                    (25.0, 32.0, 15.0, -40.0),
                    (15.0, 25.0, 8.0, -15.0),
                )
            )
        )
        spline = _MinimumJerkSpline(times, waypoints)

        for index, boundary in enumerate(times):
            np.testing.assert_allclose(spline(boundary), waypoints[index], atol=1e-12)
            np.testing.assert_allclose(spline(boundary, 1), 0.0, atol=1e-12)
            np.testing.assert_allclose(spline(boundary, 2), 0.0, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
