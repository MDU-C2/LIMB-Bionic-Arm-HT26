"""Independent regression tests for the three Natural Motion V9 corrections."""

import unittest

import numpy as np

from aurora.simulation.dmp.dmp import _forcing_scale
from aurora.simulation.dmp.v9 import aggregate_trajectory, fit_v9, rollout_v9


class V9CorrectionTests(unittest.TestCase):
    def test_absolute_forcing_scale_is_continuous_across_zero_and_sign_changes(self):
        displacement = np.asarray((-0.021, -0.019, 0.0, 0.019, 0.021))
        np.testing.assert_array_equal(_forcing_scale(displacement, "absolute"), np.ones(5))

    def test_one_global_dmp_has_no_phase_state_resets(self):
        phase = np.linspace(0.0, 1.0, 201)
        reference = np.column_stack([
            0.3 * np.sin(np.pi * phase),
            0.2 * np.sin(2 * np.pi * phase),
            0.15 * np.sin(np.pi * phase) + 0.1 * phase,
            -0.1 * np.sin(2 * np.pi * phase),
        ])
        model = fit_v9(reference, 8.0, 30, 1.0)
        position, velocity, acceleration = rollout_v9(model, reference)
        self.assertEqual(position.shape, (201, 4))
        self.assertTrue(np.all(np.isfinite(velocity)))
        self.assertTrue(np.all(np.isfinite(acceleration)))
        # A global rollout has one evolving state, including at the former phase indices.
        for boundary in (40, 80, 120, 160):
            self.assertLess(np.linalg.norm(velocity[boundary + 1] - velocity[boundary - 1]), 1.0)

    def test_forcing_and_endpoints_share_equal_contribution_representation(self):
        first = np.linspace(np.zeros(4), np.ones(4), 21)
        second = np.linspace(np.ones(4), 2 * np.ones(4), 21)
        aggregate = aggregate_trajectory([first, second])
        np.testing.assert_allclose(aggregate, (first + second) / 2)
        np.testing.assert_allclose(aggregate[0], np.full(4, 0.5))
        np.testing.assert_allclose(aggregate[-1], np.full(4, 1.5))


if __name__ == "__main__":
    unittest.main()
