# Majd, Christian
"""Exercise the interactive task modules with real headless physics."""

from __future__ import annotations

import csv
import io
import os
import tempfile
import unittest
from collections import defaultdict
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pybullet as p
import pygame

from aurora.sensors.fusion import anatomical_reference_angles
from aurora.sensors.live_input import LiveFusionSnapshot
from aurora.simulation.interactive.arm_control import get_angles_deg
from aurora.simulation.interactive.live_setup import LiveSetup
from aurora.simulation.interactive.runtime import InteractiveSimulator
from aurora.simulation.interactive.settings import (
    LEFT_ARM_LIMITS_DEG,
    TABLETOP_ENTRY_POSES_DEG,
    parse_args,
)
from aurora.simulation.model.joint_limits import FINGER_LIMITS_DEG, finger_joint_angles_rad


class KeyboardLayoutTests(unittest.TestCase):
    def test_camera_scene_keeps_reference_joint_stops(self):
        from aurora.simulation.interactive.arm_control import set_shoulder

        simulator = InteractiveSimulator(parse_args(["--control", "camera-imu"]))
        simulator.args.headless = True
        self.addCleanup(simulator.close)
        with redirect_stdout(io.StringIO()):
            simulator.initialize_scene()
            simulator.initialize_arm()
        set_shoulder(simulator.arm, z=-65)
        self.assertEqual(simulator.arm.shoulder.angle_z, -40)
        for name in LEFT_ARM_LIMITS_DEG:
            info = p.getJointInfo(simulator.robot_body, simulator.joint_indices[name])
            self.assertLess(info[8], info[9], name)

    def test_table_blocking_keyboard_start_is_rejected(self):
        simulator = InteractiveSimulator(parse_args(["--table-gap-cm", "14"]))
        simulator.args.headless = True
        self.addCleanup(simulator.close)
        with redirect_stdout(io.StringIO()):
            simulator.initialize_scene()
            with self.assertRaisesRegex(SystemExit, "Reset lab"):
                simulator.initialize_arm()


class InteractiveRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        self.capture = redirect_stdout(self.output)
        self.capture.__enter__()
        self.addCleanup(self.capture.__exit__, None, None, None)
        self.environment = patch.dict(
            os.environ, {"SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy"}
        )
        self.environment.start()
        self.addCleanup(self.environment.stop)
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.simulator = InteractiveSimulator(parse_args([]))
        self.addCleanup(self.simulator.close)
        connect = p.connect
        with patch(
            "aurora.simulation.interactive.scene.p.connect",
            side_effect=lambda _mode: connect(p.DIRECT),
        ):
            self.simulator.initialize_scene()
        self.simulator.initialize_arm()
        self.simulator.initialize_hud()
        self.simulator.initialize_task()
        self.simulator.start_live_input()
        # Tk is represented by widgets that accept updates; physics and HUD are real.
        self.simulator.sensor_window = Mock()
        self.simulator.sensor_vars = defaultdict(Mock)
        self.simulator.torque_graph = Mock()
        self.simulator.joint_names_map = {name: name for name in LEFT_ARM_LIMITS_DEG}
        self.frame()

    def test_keyboard_lab_has_two_tables_torso_and_measured_chain(self):
        from math import dist

        s = self.simulator
        self.assertTrue(p.getVisualShapeData(s.torso_body))
        self.assertFalse(p.getCollisionShapeData(s.torso_body, -1))
        self.assertAlmostEqual(p.getAABB(s.supports[0])[1][2], .76)
        self.assertAlmostEqual(p.getAABB(s.table_body)[1][2], .72)
        self.assertAlmostEqual(s.table_bounds[0][1] - p.getAABB(s.supports[0])[1][1], .20)
        self.assertAlmostEqual(dist(*s.mark_centres), .30)
        shoulder, elbow, wrist = [p.getLinkState(s.robot_body, i)[4] for i in (2, 4, 5)]
        self.assertAlmostEqual(shoulder[2], 1.16, places=5)
        self.assertAlmostEqual(dist(shoulder, elbow), .36, places=5)
        self.assertAlmostEqual(dist(elbow, wrist), .30, places=5)

    def frame(self, held_keys=()):
        simulator = self.simulator
        self.assertTrue(simulator.prepare_frame())
        simulator.process_events()
        simulator.keys = defaultdict(bool, dict.fromkeys(held_keys, True))
        simulator.update_control()
        self.assertTrue(simulator.advance_physics())
        simulator.update_camera()
        simulator.draw_hud()
        simulator.update_dashboard()

    def test_keyboard_motion_reaches_physics_and_both_displays(self):
        before = self.simulator.arm.elbow.angle_x
        self.frame((pygame.K_UP,))
        self.assertGreater(self.simulator.arm.elbow.angle_x, before)
        for name, requested in get_angles_deg(self.simulator.arm).items():
            self.assertAlmostEqual(self.simulator.measured_angles_deg[name], requested, places=4)
        self.simulator.sensor_window.update.assert_called()

    def test_offline_cup_demo_grips_carries_and_lands_on_marker(self):
        from aurora.simulation.interactive.demo import DemoSequence, has_side_grip_contact

        simulator = self.simulator
        simulator.args.demo = "cup"
        simulator.demo = DemoSequence("cup")
        saw_open_side_approach = saw_grasp = False
        peak_lift = 0.0
        for _ in range(900):
            self.frame()
            if simulator.demo.status == "Approach from the side":
                self.assertGreater(simulator.arm.wrist.rotation, 75.0)
                self.assertEqual(simulator.arm.hand.curl, 0)
                hand = p.getLinkState(simulator.robot_body, simulator.hand_link_index)
                self.assertGreater(p.getMatrixFromQuaternion(hand[5])[7], 0.98)
                saw_open_side_approach = True
            if simulator.grasp_transform is not None:
                if not saw_grasp:
                    self.assertTrue(has_side_grip_contact(simulator))
                    self.assertGreater(simulator.arm.hand.curl, 0.75)
                    saw_grasp = True
                position, orientation = p.getBasePositionAndOrientation(simulator.target_body)
                peak_lift = max(peak_lift, position[2] - simulator.target_start_position[2])
                self.assertGreater(p.getMatrixFromQuaternion(orientation)[8], 0.978)
            self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.table_body, -0.001))
            self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.ground_body, -0.001))
            if simulator.demo.finished:
                break
        self.assertTrue(saw_open_side_approach)
        self.assertTrue(saw_grasp)
        self.assertGreater(peak_lift, 0.05)
        self.assertEqual(simulator.demo.status, "Cup placed on the marker")
        self.assertIsNone(simulator.grasp_transform)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        self.assertFalse(simulator.demo.finished)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_b))
        self.frame()
        self.assertIsNone(simulator.demo)

    def test_offline_gesture_demo_waves_and_opens_the_hand(self):
        from aurora.simulation.interactive.demo import DemoSequence

        simulator = self.simulator
        simulator.demo = DemoSequence("gesture")
        max_curl = 0.0
        wrist_angles = []
        for _ in range(800):
            self.frame()
            max_curl = max(max_curl, simulator.arm.hand.curl)
            if simulator.demo.status.startswith("Wave"):
                wrist_angles.append(simulator.arm.wrist.rotation)
            self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.table_body, -0.001))
            if simulator.demo.finished:
                break
        self.assertEqual(simulator.demo.status, "Gesture complete")
        self.assertGreater(max_curl, 0.5)
        self.assertEqual(simulator.arm.hand.curl, 0)
        self.assertGreater(max(wrist_angles), 70)
        self.assertLess(min(wrist_angles), 20)

    def test_space_survives_a_render_without_physics_and_is_consumed_once(self):
        simulator = self.simulator
        simulator.auto_grasp_pending = True
        simulator.auto_grasp_phase = "reach"
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
        simulator.process_events()
        simulator.process_events()
        simulator.update_grasp()
        self.assertFalse(simulator.auto_grasp_pending)
        simulator.update_grasp()
        self.assertFalse(simulator.auto_grasp_pending)

    def test_paused_live_setup_initializes_and_refreshes_contact_display(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.initialize_task()
        self.assertTrue(all(force == 0 for force in simulator.fingertip_force_n.values()))
        simulator.live_feedback_active = False
        simulator.live_sensor_input = Mock()
        simulator.live_sensor_input.poll.return_value = LiveFusionSnapshot(
            None, {}, False, False, "Waiting for sensors"
        )
        forces = dict.fromkeys(simulator.fingertip_force_n, 0.0)
        forces["thumb"] = 0.2
        simulator.target_contact_feedback = Mock(return_value=(set(), forces))
        before = get_angles_deg(simulator.arm)
        self.frame()
        self.assertEqual(simulator.fingertip_force_n, forces)
        self.assertEqual(get_angles_deg(simulator.arm), before)
        self.assertIsNone(simulator.grasp_transform)
        simulator.sensor_window.update.assert_called()

    def test_hidden_dashboard_does_not_disable_setup_safety_transitions(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        source = Mock()
        source.reader.connection_generation = 1
        source.grip_source = "emg"
        source.poll.return_value = LiveFusionSnapshot(
            {"elbow_flexion": 90}, {}, True, True, "EMG lost", emg_raw=None
        )
        simulator.live_sensor_input = source
        simulator.live_setup = LiveSetup(source, {})
        simulator.live_setup.stage = "running"
        simulator.live_feedback_active = True
        simulator.sensor_window.state.return_value = "withdrawn"
        self.frame()
        self.assertFalse(simulator.live_feedback_active)
        self.assertEqual(simulator.live_setup.stage, "align")

    def test_cup_and_lowered_pose_reset_on_the_lab_table(self):
        from aurora.simulation.interactive.arm_control import set_shoulder
        from aurora.simulation.interactive.settings import (
            KEYBOARD_REST_DEG,
            TARGET_HEIGHT_M,
        )

        simulator = self.simulator
        lower, upper = simulator.table_bounds
        self.assertAlmostEqual(upper[0] - lower[0], 0.60)
        self.assertAlmostEqual(upper[1] - lower[1], 0.60)
        tabletop_shape = p.getCollisionShapeData(simulator.table_body, -1)[0]
        self.assertAlmostEqual(tabletop_shape[3][0], 0.60)
        self.assertAlmostEqual(tabletop_shape[3][1], 0.60)
        self.assertAlmostEqual(
            simulator.target_start_position[2] - TARGET_HEIGHT_M / 2, 0.72 + 0.002
        )
        self.assertEqual(get_angles_deg(simulator.arm), KEYBOARD_REST_DEG)
        self.assertAlmostEqual(upper[2], .72)
        self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.table_body, 0))
        set_shoulder(simulator.arm, y=74)
        self.frame()
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        self.assertEqual(get_angles_deg(simulator.arm), KEYBOARD_REST_DEG)

    def test_live_reset_keeps_the_tabletop_alignment_pose(self):
        from aurora.simulation.interactive.settings import LIVE_ALIGNMENT_POSE_DEG

        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_sensor_input = Mock()
        simulator.live_sensor_input.poll.return_value = LiveFusionSnapshot(
            angles=None,
            sensors={},
            camera_ready=False,
            imu_ready=False,
            status="waiting",
        )
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        self.assertEqual(get_angles_deg(simulator.arm), LIVE_ALIGNMENT_POSE_DEG)
        self.assertFalse(simulator.live_feedback_active)
        self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.table_body, -0.001))

    def test_live_zero_can_map_a_tabletop_human_pose_to_lowered_sim_arm(self):
        from aurora.sensors.fusion import (
            interactive_control_targets,
            retarget_reference,
        )
        from aurora.simulation.interactive.settings import LOWERED_POSE_DEG

        simulator = self.simulator
        live = Mock(depth=False, grip_source="emg")
        live.reader.connection_generation = 1
        live.reader.latest.return_value = {"imu_calibrated": True}
        human_pose = {"shoulder_flexion": 45, "shoulder_abduction": 35, "elbow_flexion": 45}
        live.raw_camera_angles = human_pose
        valid = LiveFusionSnapshot(
            angles=human_pose, sensors={"upper": {}, "forearm": {}}, camera_ready=True,
            imu_ready=True, status="ready", calibration_valid=True, emg_raw=100,
        )
        simulator.args.control = "camera-imu"
        simulator.live_sensor_input = live
        guide = simulator.live_setup = LiveSetup(live, {})
        guide.latest_snapshot = valid
        guide.stage = "running"
        simulator.live_feedback_active = True
        simulator.set_live_zero(lowered=True)
        simulator.process_events()

        self.assertEqual(get_angles_deg(simulator.arm), LOWERED_POSE_DEG)
        self.assertFalse(simulator.live_feedback_active)
        guide.update(valid, now=10)
        guide.update(valid, now=12.1)
        live.calibrate.assert_called_once_with(guide.reference)
        guide.update(valid, now=12.2)
        self.assertEqual(guide.stage, "ready")
        live.calibrate_emg.assert_not_called()
        targets = interactive_control_targets(retarget_reference(human_pose, human_pose, guide.reference))
        self.assertEqual(targets["shoulder_y"], LOWERED_POSE_DEG["shoulder_y"])
        flex = {**human_pose, "shoulder_flexion": 55}
        targets = interactive_control_targets(retarget_reference(flex, human_pose, guide.reference))
        self.assertAlmostEqual(targets["shoulder_y"], LOWERED_POSE_DEG["shoulder_y"] - 10)

    def test_replay_reset_pauses_playback(self):
        simulator = self.simulator
        simulator.args.replay = Path("trial.json")
        simulator.args.control = "camera-imu"
        simulator.live_sensor_input = Mock()
        simulator.live_sensor_input.poll.return_value = LiveFusionSnapshot(
            None, {}, False, False, "recorded"
        )
        simulator.setup_text = Mock()
        simulator.setup_button = Mock()
        simulator.live_sensor_input.ended = False
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        simulator.live_sensor_input.pause.assert_called_once()
        self.assertFalse(simulator.live_feedback_active)

    def test_graph_calibration_cannot_skip_alignment_or_rest(self):
        simulator = self.simulator
        live = simulator.live_sensor_input = Mock(grip_source="emg")
        simulator.live_setup = LiveSetup(live, {})
        simulator.calibrate_live_emg()
        self.assertFalse(simulator.calibrate_live_emg_strength())
        live.calibrate_emg.assert_not_called()
        live.calibrate_emg_strength.assert_not_called()
        self.assertEqual(simulator.live_setup.stage, "align")
        simulator.live_setup.stage = "rest"
        self.assertFalse(simulator.calibrate_live_emg_strength())
        live.calibrate_emg_strength.assert_not_called()
        simulator.calibrate_live_emg()
        live.calibrate_emg.assert_called_once()

    def test_legacy_serial_control_does_not_enter_the_ble_guide(self):
        simulator = self.simulator
        simulator.args = parse_args(["--control", "camera-imu", "--port", "COM5"])
        simulator.setup_text = Mock()
        simulator.setup_button = Mock()
        live = Mock(reader=SimpleNamespace())
        with patch("aurora.simulation.interactive.runtime.LiveSensorInput", return_value=live):
            simulator.start_live_input()
        self.assertIsNone(simulator.live_setup)
        simulator.live_snapshot = LiveFusionSnapshot({"elbow_flexion": 90}, {}, True, False, "USB")
        simulator.advance_live_setup()
        live.calibrate.assert_called_once()
        self.assertTrue(simulator.live_feedback_active)

    def test_camera_playback_fingers_stay_inside_the_loaded_joint_limits(self):
        from aurora.simulation.pose_playback import FINGER_JOINTS, apply_finger_commands
        from aurora.simulation.trajectory_playback import joint_index

        robot = self.simulator.robot_body
        joints = {
            finger: tuple(joint_index(robot, name) for name in names)
            for finger, names in FINGER_JOINTS.items()
        }
        for curl in (0.0, 0.5, 1.0):
            apply_finger_commands(robot, joints, dict.fromkeys(FINGER_JOINTS, curl))
            for finger_joints in joints.values():
                for joint in finger_joints:
                    info = p.getJointInfo(robot, joint)
                    angle = p.getJointState(robot, joint)[0]
                    self.assertGreaterEqual(angle, info[8])
                    self.assertLessEqual(angle, info[9])

    def test_shoulder_and_marks_follow_lab_edge_offsets(self):
        from aurora.simulation.interactive.kinematics import is_reachable
        from aurora.simulation.interactive.settings import TARGET_RADIUS_M

        simulator = self.simulator
        lower, upper = simulator.table_bounds
        self.assertAlmostEqual(simulator.robot_position[0] - lower[0], .17)
        self.assertAlmostEqual(lower[1] - simulator.robot_position[1], .28)
        self.assertAlmostEqual(simulator.robot_position[2], 1.16)
        self.assertAlmostEqual(TARGET_RADIUS_M, .035)
        self.assertAlmostEqual(simulator.target_start_position[0] - lower[0], .15)
        self.assertAlmostEqual(upper[0] - simulator.target_destination_position[0], .15)
        for position in (simulator.target_start_position, simulator.target_destination_position):
            for axis in (0, 1):
                self.assertGreater(position[axis] - TARGET_RADIUS_M, lower[axis])
                self.assertLess(position[axis] + TARGET_RADIUS_M, upper[axis])
        self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.target_body, -0.001))
        self.assertEqual(p.getCollisionShapeData(simulator.destination_marker_body, -1), ())
        # The cup is on mark 2. Its mounted-frame
        # azimuth must still fit the negative-Z joint range.
        self.assertLess(simulator.target_relative_position[0], 0)
        self.assertTrue(is_reachable(simulator.target_relative_position)[0])

    def check_clearance(self):
        sim = self.simulator
        for body in (sim.table_body, *sim.supports):
            self.assertFalse(p.getClosestPoints(sim.robot_body, body, 0))

    def space_from_manual_pose(self):
        sim = self.simulator
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
        saw_entry = False
        for _ in range(1000):
            previous = sim.arm.shoulder.angle_z
            self.frame()
            self.assertLess(abs(sim.arm.shoulder.angle_z - previous), 1.0)
            self.check_clearance()
            saw_entry |= sim.reach_entry_index is not None
            if not sim.auto_grasp_pending:
                break
        self.assertTrue(saw_entry)
        self.assertIsNotNone(sim.grasp_transform, sim.notice_text)
        self.assertIn("thumb", sim.active_fingertips)
        self.assertGreaterEqual(len(sim.active_fingertips), 2)

    def test_d_moves_outward_then_space_goes_around_the_table(self):
        sim = self.simulator
        initial_x = sim.hand_position[0]
        for _ in range(50):
            self.frame((pygame.K_d,))
            self.check_clearance()
        self.assertLess(sim.hand_position[0], initial_x - .01)
        self.assertGreater(sim.hardware_angles_deg["shoulder_z"], 31)
        for _ in range(90):
            self.frame((pygame.K_d,))
            self.check_clearance()
        self.assertGreater(sim.hardware_angles_deg["shoulder_z"], 50)
        self.space_from_manual_pose()

    def test_space_keeps_equivalent_keyboard_turns(self):
        from aurora.simulation.interactive.arm_control import set_pose

        sim = self.simulator
        initial = get_angles_deg(sim.arm)
        turns = dict(zip(initial, (360, -360, 720, -720, 360), strict=True))
        set_pose(sim.arm, {name: angle + turns[name] for name, angle in initial.items()})
        self.frame()
        self.space_from_manual_pose()
        for name, angle in get_angles_deg(sim.arm).items():
            self.assertLess(abs(angle - turns[name]), 180, name)

    def test_space_retracts_from_old_five_degree_pose_before_bending(self):
        from aurora.simulation.interactive.arm_control import set_shoulder

        sim = self.simulator
        # Reproduce the old saved pose that started inside the bench edge.
        set_shoulder(sim.arm, z=-5)
        self.frame()
        bench = sim.supports[0]

        def gap():
            return min(pt[8] for pt in p.getClosestPoints(sim.robot_body, bench, .1))

        previous = gap()
        self.assertLess(previous, 0)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_SPACE))
        self.frame()
        for _ in range(90):
            self.frame()
            self.assertFalse(p.getClosestPoints(sim.robot_body, sim.table_body, 0))
            current = gap()
            self.assertGreater(current, previous)
            self.assertEqual(sim.arm.elbow.angle_x, 0)
            if current > .003:
                break
            previous = current
        self.assertGreater(current, .003)

    def test_motor_mode_d_then_space_clears_both_tables(self):
        self.simulator.dynamic_mode = True
        for _ in range(140):
            self.frame((pygame.K_d,))
            self.check_clearance()
        self.assertGreater(self.simulator.hardware_angles_deg["shoulder_z"], 50)
        self.space_from_manual_pose()

    def test_keyboard_arm_joints_pass_ht25_stops_and_hold_on_release(self):
        sim = self.simulator
        for key, name, frames in (
            (pygame.K_d, "shoulder_z", 140),
            (pygame.K_s, "shoulder_y", 32),
            (pygame.K_e, "shoulder_x", 175),
            (pygame.K_DOWN, "elbow_x", 35),
            (pygame.K_RIGHT, "wrist_rotation", 100),
            (pygame.K_LEFT, "wrist_rotation", 10),
        ):
            with self.subTest(name=name, key=key):
                pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
                self.frame()
                for _ in range(frames):
                    self.frame((key,))
                    self.check_clearance()
                value = sim.measured_angles_deg[name]
                self.assertNotEqual(value, LEFT_ARM_LIMITS_DEG[name].clamp(value))
                self.frame()
                self.assertAlmostEqual(sim.measured_angles_deg[name], value, places=4)

    def test_keyboard_urdf_frees_only_arm_joints(self):
        sim = self.simulator
        for name, index in sim.joint_indices.items():
            info = p.getJointInfo(sim.robot_body, index)
            if name in LEFT_ARM_LIMITS_DEG:
                self.assertGreater(info[8], info[9], name)  # Continuous joint
            else:
                self.assertLessEqual(info[8], info[9], name)

    def test_custom_table_space_requires_opposing_contacts(self):
        # A 1 cm wider table used to stop the hand 10 cm away and attach an untouched cup.
        sim = self.simulator
        sim.target_start_position[0] += .005
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        self.space_from_manual_pose()

    def test_lowering_a_held_cup_stops_at_the_table_and_can_reverse(self):
        self.space_from_manual_pose()
        sim = self.simulator
        for _ in range(40):
            self.frame((pygame.K_s,))
            self.assertFalse(p.getClosestPoints(sim.target_body, sim.table_body, -0.0001))
        self.assertIn("clearance", sim.notice_text)
        for _ in range(40):
            self.frame((pygame.K_w,))
        self.assertGreater(sim.target_position[2], sim.target_start_position[2] + .02)

    def test_inward_swing_stops_at_bench_then_space_clears_both_tables(self):
        sim = self.simulator
        for _ in range(170):
            self.frame((pygame.K_a,))
            self.check_clearance()
        self.assertIn("clearance", sim.notice_text)
        self.assertGreater(sim.hardware_angles_deg["shoulder_z"], 5)
        self.assertLess(sim.hardware_angles_deg["shoulder_z"], 28)
        self.space_from_manual_pose()

    def test_scene_window_camera_guide_and_precision_keys(self):
        sim = self.simulator
        commands = {ord("3"): p.KEY_WAS_TRIGGERED, ord("t"): p.KEY_WAS_TRIGGERED,
                    p.B3G_CONTROL: p.KEY_IS_DOWN, p.B3G_LEFT_ARROW: p.KEY_IS_DOWN}
        with patch.object(p, "getKeyboardEvents", return_value=commands):
            self.frame()
        self.assertEqual(sim.camera_mode, "hand")
        self.assertFalse(sim.hud_visible)
        self.assertAlmostEqual(sim.arm.wrist.rotation, -25 * sim.loop_dt_s)

    def test_open_key_cancels_assisted_grasp(self):
        sim = self.simulator
        sim.interact_requested = True
        self.frame()
        self.assertTrue(sim.auto_grasp_pending)
        self.frame((pygame.K_g,))
        self.assertFalse(sim.auto_grasp_pending)
        self.assertIsNone(sim.reach_entry_index)
        self.assertIsNone(sim.grasp_transform)

    def test_pybullet_d_and_manual_lift_respect_table_clearance(self):
        sim = self.simulator
        with patch.object(p, "getKeyboardEvents", return_value={ord("d"): p.KEY_IS_DOWN}):
            for _ in range(140):
                self.frame()
                self.check_clearance()
        self.assertGreater(sim.hardware_angles_deg["shoulder_z"], 50)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        self.assertAlmostEqual(sim.hardware_angles_deg["shoulder_z"], 28)
        for _ in range(160):
            self.frame((pygame.K_w,))
            self.check_clearance()
        self.assertIn("clearance", sim.notice_text)

    def test_guided_entry_clears_both_tables(self):
        simulator = self.simulator
        initial_height = simulator.hand_position[2]
        for _ in range(1000):
            self.frame((pygame.K_h,))
            for body in [simulator.table_body, *simulator.supports]:
                self.assertFalse(p.getClosestPoints(simulator.robot_body, body, -.001))
            if simulator.h_contact_stop:
                break
        self.assertTrue(simulator.h_contact_stop)
        self.assertGreater(simulator.hand_position[2], initial_height + .2)

    def test_cup_can_be_lifted_carried_right_and_released_on_table(self):
        import math

        from aurora.simulation.interactive.arm_control import set_elbow, set_shoulder
        from aurora.simulation.interactive.kinematics import calculate_ik_angles

        simulator = self.simulator
        relative_x, relative_y, relative_z = simulator.target_relative_position
        shoulder, elbow = calculate_ik_angles(math.hypot(relative_x, relative_y), relative_z)
        azimuth = 90 - math.degrees(math.atan2(relative_y, relative_x))
        set_shoulder(simulator.arm, x=0, y=shoulder, z=azimuth)
        set_elbow(simulator.arm, x=elbow)
        self.frame()
        self.assertLess(simulator.hand_target_distance, 0.025)
        self.frame((pygame.K_f,))
        self.assertIsNotNone(simulator.grasp_transform)

        current = (0, shoulder, azimuth, elbow)
        # Lift first, swing inward, then use upper-arm rotation to carry right.
        for waypoint in ((0, 25, azimuth, elbow), (0, 25, -5, 40), (-12, 45, -5, 40)):
            for step in range(1, 26):
                angles = tuple(
                    start + (end - start) * step / 25
                    for start, end in zip(current, waypoint, strict=True)
                )
                set_shoulder(simulator.arm, x=angles[0], y=angles[1], z=angles[2])
                set_elbow(simulator.arm, x=angles[3])
                self.frame()
                for body in (simulator.robot_body, simulator.target_body):
                    self.assertFalse(p.getClosestPoints(body, simulator.table_body, -0.001))
            current = waypoint

        self.assertTrue(p.getClosestPoints(simulator.robot_body, simulator.target_body, -0.001))
        held_pose = p.getBasePositionAndOrientation(simulator.target_body)
        self.frame((pygame.K_g,))
        self.assertIsNone(simulator.grasp_transform)
        velocity, _ = p.getBaseVelocity(simulator.target_body)
        self.assertLess(math.hypot(*velocity[:2]), 0.01)
        for _ in range(120):
            self.frame()
        position, _ = p.getBasePositionAndOrientation(simulator.target_body)
        self.assertGreater(position[0], simulator.target_start_position[0] + 0.20)
        self.assertLess(math.dist(position[:2], simulator.target_destination_position[:2]), 0.04)
        self.assertTrue(p.getContactPoints(simulator.target_body, simulator.table_body))
        self.assertFalse(simulator.target_collision_pending)
        p.resetBasePositionAndOrientation(simulator.target_body, *held_pose)
        p.performCollisionDetection()
        self.assertTrue(p.getContactPoints(simulator.robot_body, simulator.target_body))

    def test_motor_driven_raise_clears_the_60_cm_table(self):
        simulator = self.simulator
        simulator.dynamic_mode = True
        initial_height = simulator.hand_position[2]
        for _ in range(1000):
            self.frame((pygame.K_h,))
            for body in [simulator.table_body, *simulator.supports]:
                self.assertFalse(p.getClosestPoints(simulator.robot_body, body, -0.001))
            if simulator.reach_entry_index == len(TABLETOP_ENTRY_POSES_DEG):
                break
        self.assertEqual(simulator.reach_entry_index, len(TABLETOP_ENTRY_POSES_DEG))
        self.assertAlmostEqual(simulator.measured_angles_deg["shoulder_y"], 45, delta=.5)
        self.assertGreater(simulator.hand_position[2], initial_height + 0.2)

    def test_motor_driven_approach_grasp_and_rightward_transfer_clear_table(self):
        from aurora.simulation.interactive.arm_control import set_elbow, set_shoulder, set_wrist

        simulator = self.simulator
        simulator.dynamic_mode = True
        for _ in range(1000):
            self.frame((pygame.K_h,))
            self.assertFalse(p.getClosestPoints(simulator.robot_body, simulator.table_body, -0.001))
        self.assertTrue(simulator.h_contact_stop)
        for _ in range(40):
            self.frame((pygame.K_f,))
            if simulator.grasp_constraint is not None:
                break
        self.assertIsNotNone(simulator.grasp_constraint)
        for waypoint in (
            (25, simulator.arm.shoulder.angle_z, simulator.arm.elbow.angle_x),
            (25, -5, 40),
        ):
            set_shoulder(simulator.arm, x=0, y=waypoint[0], z=waypoint[1])
            set_elbow(simulator.arm, x=waypoint[2])
            for _ in range(120):
                self.frame()
                for body in (simulator.robot_body, simulator.target_body):
                    self.assertFalse(p.getClosestPoints(body, simulator.table_body, -0.001))
        self.frame((pygame.K_g,))
        self.assertIsNone(simulator.grasp_constraint)
        set_wrist(simulator.arm, 90)
        for _ in range(180):
            self.frame((pygame.K_g,))
        position, _ = p.getBasePositionAndOrientation(simulator.target_body)
        self.assertGreater(position[0], simulator.target_start_position[0] + 0.20)
        self.assertTrue(p.getContactPoints(simulator.target_body, simulator.table_body))

    def test_manual_grasp_release_and_reset_restore_the_scene(self):
        simulator = self.simulator
        from aurora.simulation.interactive.arm_control import set_pose
        from aurora.simulation.interactive.demo import CUP_SIDE_GRIP

        set_pose(simulator.arm, dict(zip(get_angles_deg(simulator.arm), CUP_SIDE_GRIP, strict=True)))
        self.frame()
        self.frame((pygame.K_f,))
        self.assertIsNone(simulator.grasp_transform)
        for _ in range(40):
            self.frame((pygame.K_f,))
            if simulator.grasp_transform is not None:
                break
        self.assertIsNotNone(simulator.grasp_transform)
        self.assertIsNone(simulator.target_anchor_constraint)
        self.frame((pygame.K_g,))
        self.assertIsNone(simulator.grasp_transform)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_r))
        self.frame()
        position, _orientation = p.getBasePositionAndOrientation(simulator.target_body)
        self.assertEqual(tuple(position), tuple(simulator.target_start_position))
        self.assertIsNotNone(simulator.target_anchor_constraint)
        self.assertFalse(simulator.auto_grasp_pending)
        self.assertFalse(simulator.target_collision_pending)

    def test_live_targets_and_grip_follow_existing_limits(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = True
        simulator.live_sensor_input = Mock()
        simulator.live_sensor_input.poll.return_value = LiveFusionSnapshot(
            angles={"shoulder_flexion": 60.0, "elbow_flexion": 50.0},
            sensors={},
            camera_ready=True,
            imu_ready=False,
            status="Camera OK",
            hand_curl=0.8,
            grip_source="EMG",
        )
        before = simulator.arm.elbow.angle_x
        self.frame()
        self.assertGreater(simulator.arm.elbow.angle_x, before)
        self.assertGreater(simulator.arm.hand.curl, 0)
        self.assertEqual(simulator.arm.hand.curl, 0.8 * 1.5)
        self.assertEqual(simulator.arm.elbow.angle_x, 50.0)
        for name, value in get_angles_deg(simulator.arm).items():
            self.assertEqual(LEFT_ARM_LIMITS_DEG[name].clamp(value), value)

    def test_live_alignment_waits_for_a_new_snapshot_after_calibration(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = False
        simulator.live_sensor_input = Mock()
        simulator.live_sensor_input.poll.return_value = LiveFusionSnapshot(
            angles={"elbow_flexion": 50.0},
            sensors={},
            camera_ready=True,
            imu_ready=False,
            status="Camera OK",
        )
        before = get_angles_deg(simulator.arm)
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_l))
        self.frame()
        simulator.live_sensor_input.calibrate.assert_called_once_with(
            anatomical_reference_angles(before)
        )
        self.assertTrue(simulator.live_feedback_active)
        self.assertIsNone(simulator.live_snapshot)
        self.assertEqual(get_angles_deg(simulator.arm), before)

    def test_live_rotation_fallback_moves_real_joints_and_stops_at_limits(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = True
        simulator.live_snapshot = LiveFusionSnapshot(
            angles={"shoulder_flexion": 60.0, "elbow_flexion": 0.0},
            sensors={},
            camera_ready=True,
            imu_ready=False,
            status="Camera OK",
        )
        simulator.loop_dt_s = 0.1
        simulator.keys = defaultdict(bool)
        # The PyBullet scene can have focus instead of the controller window.
        simulator.bullet_events = {
            ord("e"): p.KEY_IS_DOWN,
            p.B3G_RIGHT_ARROW: p.KEY_IS_DOWN,
        }
        for _ in range(80):
            simulator.update_arm()
        self.assertEqual(simulator.arm.shoulder.angle_x, 60.0)
        self.assertEqual(simulator.arm.wrist.rotation, 140.0)
        simulator.advance_physics()
        self.assertAlmostEqual(simulator.measured_angles_deg["shoulder_x"], 60.0, places=4)
        self.assertAlmostEqual(simulator.measured_angles_deg["wrist_rotation"], 140.0, places=4)

        # A visible bent elbow restores the camera's axial target, despite E held.
        simulator.live_snapshot.angles["shoulder_rotation_proxy"] = 30.0
        simulator.live_snapshot.angles["elbow_flexion"] = 50.0
        simulator.update_arm()
        self.assertLess(simulator.arm.shoulder.angle_x, 60.0)
        self.assertEqual(simulator.manual_motion.velocity_deg_s["shoulder_x"], 0.0)

        simulator.live_snapshot.angles.pop("shoulder_rotation_proxy")
        simulator.bullet_events = {
            ord("q"): p.KEY_IS_DOWN,
            p.B3G_LEFT_ARROW: p.KEY_IS_DOWN,
        }
        for _ in range(80):
            simulator.update_arm()
        self.assertEqual(simulator.arm.shoulder.angle_x, -60.0)
        self.assertEqual(simulator.arm.wrist.rotation, 0.0)
        simulator.advance_physics()
        self.assertAlmostEqual(simulator.measured_angles_deg["shoulder_x"], -60.0, places=4)
        self.assertAlmostEqual(simulator.measured_angles_deg["wrist_rotation"], 0.0, places=4)

    def test_live_camera_grip_opens_and_closes_inside_urdf_limits(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = True
        simulator.live_snapshot = LiveFusionSnapshot(
            angles=None,
            sensors={},
            camera_ready=True,
            imu_ready=False,
            status="Camera OK",
            hand_curl=1.0,
            grip_source="Camera hand",
            emg_activation=0.0,
        )
        simulator.loop_dt_s = 0.1
        simulator.keys = defaultdict(bool)
        simulator.bullet_events = {}
        for target in (1.0, 0.0):
            simulator.live_snapshot.hand_curl = target
            for _ in range(24):
                simulator.update_grasp()
                self.assertAlmostEqual(simulator.arm.hand.curl, 1.5 * target)
                simulator.update_arm()
                simulator.advance_physics()
            self.assertAlmostEqual(simulator.arm.hand.curl, 1.5 * target)
            expected = finger_joint_angles_rad(simulator.arm.hand.curl)
            for name, angle in expected.items():
                joint = simulator.joint_indices[name]
                lower, upper = p.getJointInfo(simulator.robot_body, joint)[8:10]
                measured = p.getJointState(simulator.robot_body, joint)[0]
                self.assertAlmostEqual(measured, angle, places=6)
                self.assertLessEqual(lower, measured)
                self.assertLessEqual(measured, upper)

    def test_live_physics_grip_keeps_motor_speed_limits(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.dynamic_mode = True
        simulator.live_feedback_active = True
        simulator.live_snapshot = LiveFusionSnapshot(
            None, {}, True, False, "recorded", hand_curl=1.0, grip_source="EMG"
        )
        simulator.loop_dt_s = 0.1
        simulator.keys = defaultdict(bool)
        simulator.bullet_events = {}
        for target in (1.0, 0.0):
            simulator.live_snapshot.hand_curl = target
            for _ in range(24):
                before = simulator.arm.hand.curl
                simulator.update_grasp()
                progress_speed = abs(simulator.arm.hand.curl - before) / 1.5 / 0.1
                for limit in FINGER_LIMITS_DEG.values():
                    self.assertLessEqual(
                        progress_speed * (limit.upper - limit.lower),
                        limit.speed(target - before) + 1e-8,
                    )
            self.assertAlmostEqual(simulator.arm.hand.curl, 1.5 * target)

    def test_live_grip_requires_contact_and_opening_releases_the_cup(self):
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = True
        simulator.live_snapshot = LiveFusionSnapshot(
            None, {}, True, True, "recorded", hand_curl=1.0, grip_source="EMG"
        )
        simulator.loop_dt_s = 0.02
        simulator.keys = defaultdict(bool)
        simulator.bullet_events = {}
        simulator.hand_target_distance = 0.1
        forces = dict.fromkeys(FINGER_LIMITS_DEG, 0.0)
        simulator.target_contact_feedback = Mock(return_value=(set(), forces))
        simulator.update_grasp()
        self.assertIsNone(simulator.grasp_transform)
        simulator.target_contact_feedback.return_value = (
            set(),
            {**forces, "thumb": 0.2, "index": 0.2},
        )
        simulator.update_grasp()
        self.assertIsNotNone(simulator.grasp_transform)
        simulator.live_snapshot.hand_curl = 0.0
        simulator.update_grasp()
        self.assertIsNone(simulator.grasp_transform)

    def test_ble_twist_reaches_real_upper_arm_and_wrist_joints(self):
        from aurora.sensors.ble_input import BleSensorReader
        from aurora.sensors.ble_protocol import HIGH_RATE_IMU_PACKET
        from aurora.sensors.live_input import LiveSensorInput

        reader = BleSensorReader()
        for sample in range(150):
            arm_rate, wrist_rate = (0, 0) if sample < 50 else (3000, 7000)
            timestamp = 1_000_000 + sample * 10_000
            packet = HIGH_RATE_IMU_PACKET.pack(
                0x103,
                sample,
                timestamp,
                timestamp,
                0,
                1000,
                0,
                0,
                arm_rate,
                0,
                0,
                1000,
                0,
                0,
                wrist_rate,
                0,
            )
            reader.notification("imu", packet)
        controller = LiveSensorInput(grip_source="camera")
        controller.reader = reader
        controller.cv2 = SimpleNamespace(waitKey=lambda _delay: -1)
        simulator = self.simulator
        simulator.args.control = "camera-imu"
        simulator.live_feedback_active = True
        simulator.live_snapshot = controller.poll()
        simulator.loop_dt_s = 0.1
        simulator.keys = defaultdict(bool)
        simulator.bullet_events = {}
        for _ in range(40):
            simulator.update_arm()
            simulator.advance_physics()
        self.assertAlmostEqual(simulator.measured_angles_deg["shoulder_x"], 30.0, places=4)
        self.assertAlmostEqual(simulator.measured_angles_deg["wrist_rotation"], 40.0, places=4)

    def test_dynamic_mode_writes_real_torque_measurements(self):
        simulator = self.simulator
        simulator.args = parse_args(
            ["--mode", "dynamic", "--torque-out", str(Path(self.temporary.name) / "torque.csv")]
        )
        simulator.dynamic_mode = True
        simulator.initialize_task()
        for _frame in range(12):
            self.frame()
        simulator.torque_csv_file.flush()
        with simulator.args.torque_out.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 5)
        self.assertEqual({row["logical_joint"] for row in rows}, set(LEFT_ARM_LIMITS_DEG))
        self.assertTrue(all(float(row["time_s"]) > 0 for row in rows))
        self.assertIsNotNone(simulator.physics_snapshot)


if __name__ == "__main__":
    unittest.main()
