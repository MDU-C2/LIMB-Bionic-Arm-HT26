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

    def test_custom_layout_is_shared_by_gui_keyboard_and_v11(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        from aurora.gui.simulation_tabs import SimulationTabsMixin
        from aurora.simulation.dmp.table_settings import DIMENSIONS, tabletop
        from aurora.simulation.interactive.settings import parse_args

        table = (66, 55, 71.5, 32)
        gui = SimpleNamespace()
        for key, value in zip(DIMENSIONS, table, strict=True):
            setattr(gui, f"table_{key}_cm", Mock(get=Mock(return_value=str(value))))
        args = SimulationTabsMixin._table_arguments(gui)
        self.assertEqual(parse_args(args).table, table)
        parser = argparse.ArgumentParser()
        add_table_arguments(parser)
        args = SimulationTabsMixin._table_arguments(gui, v11=True)
        self.assertEqual(tuple(vars(parser.parse_args(args)).values()), table)
        lo, hi, marks = tabletop(table)
        np.testing.assert_allclose(lo, [-.53, .36, .715])
        np.testing.assert_allclose(hi, [.13, .91, .715])
        np.testing.assert_allclose(marks, [[-.35, .625, .765], [-.05, .625, .765]])
        with self.assertRaises(ValueError):
            tabletop((60, 60, float("nan"), 28))
        with self.assertRaises(ValueError):
            tabletop(table, [.5, .5, .5, .5])

    def test_learned_profiles(self):
        profiles = v11.profiles()
        self.assertEqual(len(profiles), 7)
        with np.load(v11.ROOT / "model.npz") as data:
            for name, curve in profiles.items():
                np.testing.assert_allclose(curve(np.linspace(0, 1, 201)), data[name], atol=1e-10)
                np.testing.assert_allclose(curve([0, 1]), [0, 1], atol=1e-10)

    def test_encoder_bias_uses_settled_joint_readings(self):
        pose = np.array([25., 85., 35., 47., 90.])
        bias = np.array([.56, -.75, .23, .35, -.15])
        samples = np.tile(pose + bias, (24, 1))
        samples[0] += 3.
        np.testing.assert_allclose(v11.estimate_bias(samples, pose), bias)

    def test_tactile_estimate_ignores_top_contacts_and_weak_contacts(self):
        # Only the hand-side point, surface normal and normal force are sensed.
        def point(normal, force):
            return (0, 0, 0, 8, 0, (.235, .4, .77), None, normal, 0, force)
        ignored = [point((0, 0, 1), 1.), point((1, 0, 0), .001)]
        self.assertIsNone(v11.contact_center(ignored))
        np.testing.assert_allclose(v11.contact_center(ignored + [point((1, 0, 0), .4)]), [.2, .4])

    def test_grasp_needs_sustained_opposition(self):
        held = [None] * 5 + [True]
        loose = [None] * 5 + [False]
        self.assertFalse(v11.stable_grasp([loose] * 11 + [held]))
        self.assertTrue(v11.stable_grasp([held] * 12))

    def test_retry_uses_the_same_cup_and_can_be_replayed(self):
        import tempfile
        from pathlib import Path

        from aurora.robot.v11_check import read_trace

        v11.initialize()
        self.addCleanup(v11.p.disconnect)
        # Disturb the physical cup only. Leave the planner's mark untouched.
        v11.p.resetBasePositionAndOrientation(
            v11.c, v11.A + [.01, 0, .002], v11.s.target_start_orientation
        )
        trace = v11.simulate()
        result = v11.summarize(trace)
        self.assertTrue(result["passed"], result)
        self.assertEqual(result["retries"], 1)
        self.assertEqual(result["retry_reason"], "off-centre contact")
        self.assertEqual(v11.p.getNumConstraints(), 0)
        self.assertIn("retarget", v11.s.phases)
        self.assertEqual(len(trace), len(v11.s.phases))
        with tempfile.TemporaryDirectory() as folder:
            v11.save_result(Path(folder), result, False)
            playback = read_trace(Path(folder) / "preview.npz")
            self.assertEqual(len(playback["commands"]), len(trace))

    def test_unsecured_cup_cannot_pass_or_start_transport(self):
        v11.initialize()
        self.addCleanup(v11.p.disconnect)
        trace = v11.simulate(close=0.)
        result = v11.summarize(trace)
        self.assertFalse(result["passed"])
        self.assertFalse(result["released"])
        self.assertFalse(result["carry_started"])
        self.assertLessEqual(result["retries"], 1)
        self.assertTrue(result["stop_reason"])
        self.assertEqual(trace[-1][0], "settle")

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
        self.assertAlmostEqual(np.linalg.norm(shoulder - elbow), .36, places=5)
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
