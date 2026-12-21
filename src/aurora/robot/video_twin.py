# Majd, Christian
"""Replay a single RGB recording against the existing simulated left arm."""

from math import atan2, degrees, radians
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import cv2
import numpy as np

from aurora.robot.oak_twin import StereoReplay
from aurora.robot.twin_overlay import CupMarker, RobotOverlay, show_fingers
from aurora.sensors.camera.cup_detection import CupDetector
from aurora.sensors.camera.front_arm_pose import FrontArmPose, depth_landmarks
from aurora.simulation.interactive.settings import LOWERED_POSE_DEG

WINDOW = "AURORA | Robot video and arm twin"


class VideoTracker:
    def __init__(self, stereo=None, detector=None):
        self.overlay = RobotOverlay(detector)
        self.pose = None
        self.stereo = stereo
        self.front = FrontArmPose(stereo.mode if stereo else "performance")

    def track(self, frame, index=0):
        depth = self.stereo.read(index, frame) if self.stereo else None
        intrinsics = self.stereo.intrinsics if self.stereo else None
        points, _ = self.overlay.update(frame, frame, depth, intrinsics)
        if points is None:
            return None
        upper, lower = np.diff(points[:3], axis=0)
        swing = degrees(atan2(-upper[0], upper[1]))
        bend = degrees(atan2(-lower[0], lower[1])) - swing
        curls = self.overlay.curls if self.overlay.curls is not None else np.zeros(3)
        pose = np.array([swing, np.clip(bend, 0, 130), *curls])
        if self.stereo:
            positions = depth_landmarks(points, depth, frame.shape[1::-1], self.stereo.intrinsics)
            if self.front.reference is None:
                try:
                    self.front.calibrate(positions, LOWERED_POSE_DEG)
                except ValueError:
                    return None
            source = self.stereo.timestamps[self.stereo.frames[index]]
            if self.front.stamp == source:
                return self.pose
            self.front.observe(positions, source)
            if self.front.stamp != source:
                return None
            pose[1] = self.front.display_pose["elbow_x"]
            pose = np.append(pose, self.front.display_pose["shoulder_y"])
        if self.pose is not None:
            count = 1 if self.stereo else 2
            pose[:count] = .65 * self.pose[:count] + .35 * pose[:count]
        self.pose = pose
        return self.pose


class VideoTwin:
    def __init__(self, p):
        from aurora.simulation.interactive.arm_control import AuroraArm, build_joint_index_map
        from aurora.simulation.model.robot_model import SIM_DIR, load_left_arm

        self.p = p
        self.arm = AuroraArm()
        self.cup = CupMarker(p, (0, 0, 0))
        self.body = load_left_arm(p, (0, 0, 0))
        self.joints = build_joint_index_map(self.body, p)
        visual = p.createVisualShape(p.GEOM_MESH, fileName=str(SIM_DIR / "arm" / "limb1_torso.stl"),
                                     meshScale=(.001,) * 3, rgbaColor=(.38, .44, .54, 1))
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=visual, basePosition=(-.143, 0, -.298),
                          baseOrientation=p.getQuaternionFromEuler((0, 0, -np.pi / 2)))
        self.view = p.computeViewMatrix((-.04, -1.6, -.30), (-.04, 0, -.30), (0, 0, 1))
        self.projection = p.computeProjectionMatrixFOV(40, .65, .05, 4)

    def render(self, pose):
        from aurora.simulation.interactive.arm_control import set_pose, sync_to_pybullet

        p = self.p
        swing, bend, front, back, thumb = pose[:5]
        stereo = len(pose) == 6
        arm_pose = dict(LOWERED_POSE_DEG, elbow_x=bend)
        if stereo:
            arm_pose["shoulder_y"] = pose[5]
        # Project the two links onto the image plane. The lowered pose already
        # has 15 degrees of tilt and the shoulder faces 40 degrees off centre.
        # Stereo faces the lens, with lateral swing from the RGB projection.
        tilt = p.getQuaternionFromEuler((0, radians(swing if stereo else swing - 15), 0))
        yaw = p.getQuaternionFromEuler((0, 0, radians(140 if stereo else 50)))
        _, rotation = p.multiplyTransforms((0, 0, 0), tilt, (0, 0, 0), yaw)
        p.resetBasePositionAndOrientation(self.body, (0, 0, 0), rotation)
        set_pose(self.arm, arm_pose)
        sync_to_pybullet(self.arm, self.body, self.joints, p, use_motors=False)
        # Fixed side view of the palm for the offline projection.
        p.resetJointState(self.body, self.joints["wrist_rotation"], np.pi - .35)
        show_fingers(p, self.body, self.joints, (front, back, thumb))
        rgba = p.getCameraImage(312, 480, self.view, self.projection,
                                renderer=p.ER_TINY_RENDERER)[2]
        return cv2.cvtColor(np.asarray(rgba), cv2.COLOR_RGBA2BGR)


def comparison_frame(frame, tracker, twin, index=0):
    height, width = frame.shape[:2]
    factor = min(854 / height, 960 / width, 1)
    if factor < 1:
        frame = cv2.resize(frame, (round(width * factor), round(height * factor)))
    pose = tracker.track(frame, index)
    if pose is None:
        pose = tracker.pose if tracker.pose is not None else np.zeros(5)
        label = "Waiting for RGB + depth" if tracker.stereo else "Tracking lost"
    else:
        label = "Twin  /  RGB + depth" if tracker.stereo else "Twin  /  RGB estimate"
    twin.cup.update(tracker.overlay.cup)
    rendered = twin.render(pose)
    height = frame.shape[0]
    rendered = cv2.resize(rendered, (round(height * .65), height))
    combined = np.hstack((frame, rendered))
    for x, title in ((0, "Robot video"), (frame.shape[1], label)):
        cv2.rectangle(combined, (x, 0), (x + 230, 35), (40, 31, 22), -1)
        cv2.putText(combined, title, (x + 10, 24), cv2.FONT_HERSHEY_SIMPLEX, .56,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return combined


def play_video(path, closing):
    import pybullet as p

    with TemporaryDirectory(prefix="aurora-twin-") as directory:
        cache = str(Path(directory) / "comparison.avi")
        video = cv2.VideoCapture(str(path))
        writer = None
        detector = None
        try:
            if not video.isOpened():
                raise ValueError("Cannot open this video. Choose a readable MOV or MP4.")
            fps = video.get(cv2.CAP_PROP_FPS)
            if not np.isfinite(fps) or fps <= 0:
                fps = 30
            total = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(WINDOW, 880, 660)
            p.connect(p.DIRECT)
            twin = VideoTwin(p)
            detector = CupDetector(cv2, np)
            if detector.status != "ready":
                print("Cup detection unavailable. Replaying arm tracking only.", flush=True)
            tracker = VideoTracker(StereoReplay.open(path), detector)
            if tracker.stereo:
                print("Replaying synchronized OAK-D RGB and depth.", flush=True)
            print("Preparing video twin. Playback starts after rendering.", flush=True)
            index = 0
            while not closing.is_set():
                ok, frame = video.read()
                if not ok:
                    break
                image = comparison_frame(frame, tracker, twin, index)
                if writer is None:
                    writer = cv2.VideoWriter(cache, cv2.VideoWriter_fourcc(*"MJPG"), fps, image.shape[1::-1])
                    if not writer.isOpened():
                        raise OSError("Could not cache the twin preview.")
                writer.write(image)
                index += 1
                cv2.setWindowTitle(WINDOW, f"Preparing twin | Frame {index} / {total or '?'} | Esc to close")
                cv2.imshow(WINDOW, image)
                if cv2.waitKey(1) == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    return
            if closing.is_set():
                return
            if not index:
                raise ValueError("No readable frames in this recording.")
            if tracker.stereo and index != len(tracker.stereo.frames):
                raise ValueError("Video ended before the last OAK-D frame.")
            writer.release()
            video.release()
            video = cv2.VideoCapture(cache)
            cv2.setWindowTitle(WINDOW, "Video twin | Space pause/play   R replay   Esc close")
            print(f"Playing {index} frames. Space pauses, R restarts, Esc closes.", flush=True)
            paused = False
            while not closing.is_set():
                start = monotonic()
                if not paused:
                    ok, image = video.read()
                    if not ok:
                        video.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        ok, image = video.read()
                        if not ok:
                            raise OSError("Could not replay the rendered video.")
                    cv2.imshow(WINDOW, image)
                delay = 30 if paused else max(1, round(1000 * (1 / fps - (monotonic() - start))))
                key = cv2.waitKey(delay) & 255
                if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    return
                if key == ord(" "):
                    paused = not paused
                if key in (ord("r"), ord("R")):
                    video.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    paused = False
        finally:
            if detector is not None:
                detector.close()
            video.release()
            if writer is not None:
                writer.release()
            if p.isConnected():
                p.disconnect()
            cv2.destroyAllWindows()
