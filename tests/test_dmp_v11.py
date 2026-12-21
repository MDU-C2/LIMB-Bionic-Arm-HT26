# Christian, Majd
import argparse
import unittest

import numpy as np

from aurora.gui.tool_catalog import V11_TABLE
from aurora.simulation.dmp import v11
from aurora.simulation.dmp.table_settings import DEFAULT_TABLE, add_table_arguments, validate_table


class V11Tests(unittest.TestCase):
    def test_camera_and_simulator_table_settings_match(self):
        parser = argparse.ArgumentParser()
        add_table_arguments(parser)
        self.assertEqual(DEFAULT_TABLE, (60, 60, 72, 28))
        self.assertEqual(tuple(vars(parser.parse_args([])).values()), DEFAULT_TABLE)
        self.assertEqual(tuple(field.default for field in V11_TABLE), DEFAULT_TABLE)
        for index, field in enumerate(V11_TABLE):
            values = list(DEFAULT_TABLE)
            values[index] = field.maximum
            validate_table(values)
            values[index] = field.minimum - 1
            with self.assertRaises(ValueError):
                validate_table(values)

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
        np.testing.assert_allclose([v11.A, v11.B], [[-.38, .61, .77], [-.08, .61, .77]])
        np.testing.assert_allclose(v11.s.table_bounds[1], [.07, .92, .72])
        np.testing.assert_allclose(v11.s.table_bounds[0][:2], [-.53, .32])
        v11.pose(v11.DOWN)
        shoulder, elbow, wrist = [
            np.array(v11.p.getLinkState(v11.r, i)[4]) for i in (2, 4, 5)
        ]
        self.assertAlmostEqual(shoulder[2], 1.16, places=5)
        self.assertAlmostEqual(np.linalg.norm(shoulder - elbow), .34, places=5)
        self.assertAlmostEqual(np.linalg.norm(elbow - wrist), .30, places=5)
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
            from aurora.robot.v11_check import audit, read_trace

            report = audit(out / "preview.npz", out=out)
            self.assertEqual(report["samples"], len(trace))
            self.assertEqual(len(report["rehearsal"]["target_frames"]), 9)
            self.assertFalse(report["hardware_enabled"])
            self.assertEqual(v11.s.table_contacts, 0)
            self.assertLess(v11.s.carry_drift_mm, 5)
            self.assertLess(v11.summarize(trace)["peak_tilt_deg"], 15)
            with patch.object(twin_learning, "V11", out / "preview.npz"):
                playback = twin_learning.Rollout(twin_learning.V11)
            self.assertFalse(playback.clipped)
            self.assertGreater(np.ptp(playback.wrist), 10)
            self.assertGreater(playback.grip.max(), 1)
            self.assertAlmostEqual(playback.sample(0)[0]["shoulder_y"], 90, places=3)
            self.assertAlmostEqual(playback.sample(100)[1], 0, places=3)
            v11.save_result(out, {"passed": False}, False)
            with self.assertRaises(ValueError):
                read_trace(out / "preview.npz")
