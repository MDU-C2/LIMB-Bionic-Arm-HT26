import unittest

import numpy as np

from aurora.simulation.dmp import v11


class V11Tests(unittest.TestCase):
    def test_learned_profiles(self):
        profiles = v11.profiles()
        self.assertEqual(len(profiles), 7)
        with np.load(v11.ROOT / "model.npz") as data:
            for name, curve in profiles.items():
                np.testing.assert_allclose(curve(np.linspace(0, 1, 201)), data[name], atol=1e-10)
                np.testing.assert_allclose(curve([0, 1]), [0, 1], atol=1e-10)

    def test_carry(self):
        v11.initialize()
        self.addCleanup(v11.p.disconnect)
        trace = v11.simulate()
        self.assertEqual(v11.p.getNumConstraints(), 0)
        self.assertTrue(v11.summarize(trace)["passed"])
        self.assertTrue(all(row[5] and not row[7] for row in trace if row[0] == "move"))
        self.assertEqual(trace[0][0], "rest")
        np.testing.assert_allclose(trace[0][9:], v11.DOWN, atol=0.02)
        ready = [t for t in trace if t[0] == "ready"]
        np.testing.assert_allclose(ready[-1][9:], v11.HOME, atol=0.02)
        np.testing.assert_allclose(trace[-1][9:], v11.DOWN, atol=0.02)
        self.assertEqual(v11.s.edge_contacts, 0)
        self.assertEqual(v11.s.bench_contacts, 0)

        import tempfile
        from pathlib import Path
        from unittest.mock import patch
        from aurora.robot import twin_learning

        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            v11.save_result(out, v11.summarize(trace), False)
            with patch.object(twin_learning, "V11", out / "preview.npz"):
                playback = twin_learning.Rollout(twin_learning.V11)
            self.assertFalse(playback.clipped)
            self.assertGreater(np.ptp(playback.wrist), 10)
            self.assertGreater(playback.grip.max(), 1)
            self.assertAlmostEqual(playback.sample(0)[0]["shoulder_y"], 90, places=3)
            self.assertAlmostEqual(playback.sample(100)[1], 0, places=3)
