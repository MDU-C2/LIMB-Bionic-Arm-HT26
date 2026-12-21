# Majd, Christian
"""Verify the RGB twin and its explicit hardware command boundary."""

import unittest
from math import cos, radians, sin
from unittest.mock import Mock, patch

import cv2
import numpy as np

from aurora.gui.tool_catalog import arguments_for
from aurora.robot.arm_twin import simulator_target, validate_waypoint_mapping
from aurora.robot.mug_transfer import MugTransfer
from aurora.sensors.camera.front_arm_pose import FrontArmPose, depth_landmarks
from aurora.sensors.camera.rgb_arm_pose import Link, RGBArmPose, robot_geometry

REFERENCE = {"shoulder_y": 40, "elbow_x": 30}


def synthetic_arm(upper, lower):
    shoulder = np.array((140.0, 205.0))
    upper_vector = np.array((cos(radians(upper)), sin(radians(upper))))
    lower_vector = np.array((cos(radians(lower)), sin(radians(lower))))
    elbow = shoulder + 135 * upper_vector
    wrist = elbow + 120 * lower_vector
    return [Link((shoulder + elbow) / 2, upper, 135), Link((elbow + wrist) / 2, lower, 120)], (
        shoulder, elbow, wrist
    )


class CameraTwinTests(unittest.TestCase):
    def test_robot_fingers_and_cup_share_original_image(self):
        from aurora.robot.twin_overlay import RobotOverlay

        detector = Mock()
        detector.detect.return_value = [{"bbox_xyxy": [360, 200, 440, 280], "confidence": .91}]
        overlay = RobotOverlay(detector)
        raw = np.full((480, 640, 3), 200, np.uint8)
        image = raw.copy()
        matrix = [[400, 0, 320], [0, 400, 240], [0, 0, 1]]
        depth = np.full((480, 640), 1000, np.uint16)
        depth[225:256, 385:416] = 900
        points = np.array([[320, 140], [320, 240], [320, 340], [320, 370]])
        outline = points[3], [(65, np.array([280, 405]))], points[3], [(60, np.array([260, 360]))]
        with patch("aurora.robot.twin_overlay.robot_geometry", return_value=([], points)), patch(
            "aurora.robot.twin_overlay.hand_outline", return_value=outline
        ):
            overlay.update(raw, image, depth, matrix)
        self.assertTrue((raw == 200).all())
        np.testing.assert_array_equal(image[405, 280], (45, 202, 255))
        np.testing.assert_array_equal(image[200, 360], (255, 180, 40))
        np.testing.assert_allclose(overlay.cup, [.18, -.1, -.25], atol=.001)
        self.assertTrue((overlay.curls > 0).all())
        with patch("aurora.robot.twin_overlay.robot_geometry", return_value=None):
            _, obs = overlay.update(raw, raw.copy(), None, None)
        self.assertEqual(len(obs["cup_detections"]), 1)
        self.assertIsNone(overlay.cup)

    def test_oak_replay_preserves_paired_depth_and_duplicate_frames(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from aurora.recording.oak_session import CameraSession
        from aurora.robot.oak_twin import StereoReplay, save_pair
        from aurora.robot.video_twin import VideoTracker
        from aurora.sensors.camera.oak_camera import CameraFrame, DepthFrame

        with TemporaryDirectory() as folder:
            output = Path(folder) / "robot"
            metadata = {"robot_twin": True, "complete": True,
                        "camera_intrinsics": [[400, 0, 320], [0, 400, 240], [0, 0, 1]]}
            session = CameraSession(cv2, "robot", "left", True, directory=output,
                                    raw_video=True, metadata=metadata)
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            session.start()
            try:
                for index, milliseconds in enumerate((0, 40, 160)):
                    stamp = session.started_host_monotonic_ns + milliseconds * 1_000_000
                    frame = CameraFrame(index, stamp, image, device_time_ns=stamp)
                    depth = np.full((480, 640), 1000, dtype=np.uint16)
                    if index == 2:
                        depth[180:] = 900
                    skew = 30_000_000 if index == 1 else 0
                    save_pair(session, frame, DepthFrame(index, stamp, stamp + skew, depth))
            finally:
                session.stop()
            replay = StereoReplay.open(output / "video.mp4")
            self.assertEqual(replay.frames, [0, 1, 1, 1])
            self.assertEqual(replay.read(3, image)[300, 300], 900)
            tracker = VideoTracker(replay)
            points = np.array([[320, 100], [320, 200], [320, 300], [320, 330]], dtype=float)
            with patch("aurora.robot.twin_overlay.robot_geometry", return_value=([], points)):
                resting = tracker.track(image.copy(), 0)
                reach = tracker.track(image.copy(), 1)
                self.assertLess(reach[5], resting[5])
                np.testing.assert_array_equal(tracker.track(image.copy(), 2), reach)

    def test_twin_modes_keep_raw_feedback_and_expire_invalid_links(self):
        resting = np.array([[0., 0, -1.], [0, -.25, -1.], [0, -.50, -1.]])
        jitter = resting.copy()
        jitter[1, 2] += .005
        for mode in ("performance", "balanced", "high-accuracy"):
            tracker = FrontArmPose(mode)
            tracker.calibrate(resting, REFERENCE)
            tracker.observe(resting, 1)
            tracker.observe(jitter, 1.04)
            self.assertLess(tracker.pose["shoulder_y"], 40)
            if mode == "performance":
                self.assertEqual(tracker.pose, tracker.display_pose)
            else:
                self.assertGreater(tracker.display_pose["shoulder_y"], tracker.pose["shoulder_y"])
            tracker.observe(resting * 1.5, 1.6)
            self.assertFalse(tracker.fresh(1.6))
            tracker.observe(resting, 2.)
            self.assertEqual(tracker.pose, tracker.display_pose)

    def test_camera_mode_arguments(self):
        for mode in ("balanced", "performance", "high-accuracy"):
            args = arguments_for("arm_twin", {"depth_mode": mode})
            self.assertEqual(args[args.index("--depth-mode") + 1], mode)
        with self.assertRaises(ValueError):
            arguments_for("arm_twin", {"depth_mode": "unknown"})

    def test_front_reach_uses_depth_to_lift_the_shoulder_and_bend_the_elbow(self):
        resting = np.array([[0, 0, -1.0], [0, -.25, -1.0], [0, -.50, -1.0]])
        reaching = np.array([[0, 0, -1.0], [0, -.20, -.85], [0, -.20, -.60]])
        tracker = FrontArmPose()
        tracker.calibrate(resting, REFERENCE)
        tracker.observe(reaching, 2)
        self.assertAlmostEqual(tracker.pose["shoulder_y"], 3.13, places=2)
        self.assertAlmostEqual(tracker.pose["elbow_x"], 83.13, places=2)
        self.assertTrue(tracker.fresh(2.2))
        tracker.observe(None, 2.3)
        tracker.observe(reaching * 1.5, 2.6)
        self.assertFalse(tracker.fresh(2.6))

    def test_unmirrored_depth_locations_keep_camera_right_and_forward_signs(self):
        matrix = [[400, 0, 320], [0, 400, 240], [0, 0, 1]]
        pts = [(400, 200), (420, 290), (430, 340), (440, 350)]
        depth = np.full((480, 640), 1000, dtype=np.uint16)
        depth[334:347, 424:437] = 900
        positions = depth_landmarks(pts, depth, (640, 480), matrix)
        self.assertTrue(np.all(positions[:, 0] > 0))
        self.assertGreater(positions[2, 2], positions[0, 2])
        self.assertIsNone(depth_landmarks(pts, None, (640, 480), matrix))

    def test_uses_link_angles_and_goes_stale_when_a_link_is_hidden(self):
        links, points = synthetic_arm(10, -10)
        tracker = RGBArmPose()
        tracker.calibrate(links, points, REFERENCE)
        moved, _ = synthetic_arm(20, -15)
        self.assertIsNotNone(tracker.observe(moved, 2))
        self.assertAlmostEqual(tracker.pose["shoulder_y"], 50)
        self.assertAlmostEqual(tracker.pose["elbow_x"], 45)
        self.assertNotIn("wrist_rotation", tracker.pose)
        self.assertTrue(tracker.fresh(2.2))
        self.assertIsNone(tracker.observe(moved[:1], 3))
        self.assertFalse(tracker.fresh(3))

    def test_front_lit_arm_with_larger_tan_object(self):
        image = np.full((480, 640, 3), 150, dtype=np.uint8)
        cv2.rectangle(image, (10, 260), (200, 425), (90, 150, 195), -1)
        self.assertIsNone(robot_geometry(cv2, image))
        orange = (112, 150, 228)
        cv2.rectangle(image, (240, 125), (394, 185), orange, -1)
        cv2.line(image, (388, 160), (404, 253), orange, 32)
        cv2.line(image, (409, 287), (415, 330), orange, 29)
        self.assertIsNone(robot_geometry(cv2, image))
        cv2.rectangle(image, (405, 380), (435, 410), orange, -1)
        _, points = robot_geometry(cv2, image)
        np.testing.assert_allclose(points, [[388, 165], [406, 267], [418, 380], [420, 395]], atol=14)

    def test_can_separate_the_chassis_forearm_and_palm(self):
        image = np.full((877, 571, 3), 70, dtype=np.uint8)
        orange = (5, 120, 245)
        cv2.fillPoly(image, [np.array(((50, 95), (258, 95), (290, 145), (340, 365),
                                       (293, 380), (234, 280), (50, 280)))], orange)
        cv2.fillPoly(image, [np.array(((300, 400), (355, 397), (363, 560),
                                       (309, 563)))], orange)
        cv2.fillPoly(image, [np.array(((330, 661), (368, 661), (373, 734),
                                       (328, 726)))], orange)
        result = robot_geometry(cv2, image)
        self.assertIsNotNone(result)
        links, points = result
        self.assertTrue(np.all(np.diff(points[:, 1]) > 0))
        self.assertTrue(np.allclose(points[-1], [350, 695], atol=10))
        tracker = RGBArmPose()
        tracker.calibrate(links, points[:3], REFERENCE)
        self.assertIsNotNone(tracker.observe(links, 2))
        image[645:] = 70
        self.assertIsNone(robot_geometry(cv2, image))

    def test_mapped_waypoint_outside_the_model_is_rejected(self):
        mapping = {"wrist": {"sim_zero": 0.0, "sim_per_robot": 2.0}}
        self.assertEqual(simulator_target(mapping, "wrist", 65), 130)
        with self.assertRaisesRegex(ValueError, "carry: wrist"):
            validate_waypoint_mapping(mapping, {"carry": {"wrist": 80}})

    def test_gui_requires_a_mapping_and_live_camera_for_physical_twin(self):
        with self.assertRaisesRegex(ValueError, "axis map"):
            arguments_for("arm_twin", {"live": True, "host": "orin"})


class TwinCommandTests(unittest.TestCase):
    @patch("aurora.robot.mug_transfer.monotonic", return_value=10.4)
    def test_only_explicit_taught_short_steps_are_transmitted(self, _clock):
        remote = Mock()
        motion = MugTransfer(remote, {"sim": {"elbow": 0.0}}, {"elbow": [0, 30]}, Mock())
        motion.readings = {"elbow": ({"angle": -10}, 10)}
        with self.assertRaisesRegex(ValueError, "Enable idle motion"):
            motion.start_single("elbow", 11.0)
        motion.state = "enabled"
        with self.assertRaisesRegex(ValueError, "within 5"):
            motion.start_single("elbow", 22.0)
        remote.send.assert_not_called()
        motion.start_single("elbow", 12.0)
        remote.send.assert_called_once_with(
            "pose", targets=[dict(axis="elbow", target=-12.0, speed=1.0, travel=90.0)]
        )
        self.assertEqual(motion.commanded, {"elbow": 12.0})
