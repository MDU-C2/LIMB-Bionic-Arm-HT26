# Majd
"""Replay a single RGB recording against the existing simulated left arm."""

from math import atan2, degrees, radians
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import cv2
import numpy as np

from aurora.robot.oak_twin import StereoReplay
from aurora.sensors.camera.front_arm_pose import FrontArmPose, depth_landmarks
from aurora.simulation.interactive.settings import LOWERED_POSE_DEG
from aurora.sensors.camera.rgb_arm_pose import robot_geometry

WINDOW = "AURORA | Robot video and arm twin"


def finger_rays(gray, origin, down, across, scale, angles, radii):
    """Find separate dark finger silhouettes along an arc around the joint."""
    turns = np.deg2rad(angles)
    directions = np.cos(turns[:, None]) * down + np.sin(turns[:, None]) * across
    samples = origin + directions[:, None] * (scale * radii[:, None])
    values = cv2.remap(gray, samples.astype(np.float32), None, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    dark = values < 68
    visible = dark[:, 3:12].mean(axis=1) > .66
    edges = np.flatnonzero(np.diff(np.r_[False, visible, False].astype(int)))
    rays = []
    for first, last in edges.reshape(-1, 2):
        if last - first < 3 or last - first > 48:
            continue
        mid = (first + last) // 2
        support = dark[mid - 1:mid + 2].mean(axis=0) > .5
        gaps = np.flatnonzero(~support[8:-1] & ~support[9:])
        end = 8 + gaps[0] if gaps.size else len(radii) - 1
        rays.append((angles[mid], origin + directions[mid] * scale * radii[end]))
    return rays


def hand_outline(image, points):
    _, elbow, wrist, palm = points
    scale = np.linalg.norm(wrist - elbow)
    down = (wrist - elbow) / scale
    across = np.array([-down[1], down[0]])
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    knuckles = palm + scale * (.19 * down - .05 * across)
    thumb = palm + scale * (.07 * across)
    fingers = finger_rays(gray, knuckles, down, across, scale,
                          np.arange(-26, 93), np.linspace(.09, .36, 28))
    thumbs = finger_rays(gray, thumb, down, across, scale,
                         np.arange(37, 115), np.linspace(.06, .23, 24))
    return knuckles, fingers, thumb, thumbs


def draw_tracking(image, points, outline):
    size = image.shape[0]
    width = max(2, round(size / 320))
    pixels = np.rint(points).astype(np.int32)
    cv2.polylines(image, [pixels], False, (46, 236, 154), width, cv2.LINE_AA)
    for point, label in zip(pixels, ("Shoulder", "Elbow", "Wrist", "Palm"), strict=True):
        x, y = point
        cv2.circle(image, point, width * 2, (46, 236, 154), -1, cv2.LINE_AA)
        anchor = (min(x + 12, image.shape[1] - int(size * .12)), max(18, y + 5))
        for stroke, color in [(4, (15, 20, 25)), (1, (255, 255, 255))]:
            cv2.putText(image, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, size / 1420,
                        color, stroke, cv2.LINE_AA)
    knuckles, fingers, thumb, thumbs = outline
    for origin, rays in ((knuckles, fingers), (thumb, thumbs)):
        for _, tip in rays:
            end = tuple(np.rint(tip).astype(int))
            cv2.line(image, tuple(np.rint(origin).astype(int)), end, (45, 202, 255), 2, cv2.LINE_AA)
            cv2.circle(image, end, width + 1, (45, 202, 255), -1, cv2.LINE_AA)


class VideoTracker:
    def __init__(self, stereo=None):
        self.pose = None
        self.stereo = stereo
        self.front = FrontArmPose()

    def track(self, frame, index=0):
        depth = self.stereo.read(index, frame) if self.stereo else None
        layout = robot_geometry(cv2, frame)
        if layout is None:
            return None
        _, points = layout
        outline = hand_outline(frame, points)
        draw_tracking(frame, points, outline)
        _, fingers, _, thumbs = outline
        upper, lower = np.diff(points[:3], axis=0)
        swing = degrees(atan2(-upper[0], upper[1]))
        bend = degrees(atan2(-lower[0], lower[1])) - swing
        # The edge-on hand often hides several fingers behind one another.
        # Map the two visible extremes to finger groups, keeping lost cues still.
        previous = self.pose if self.pose is not None else np.zeros(5)
        curls = previous[2:5].copy()
        if fingers:
            curls[:2] = np.clip((np.array([fingers[-1][0], fingers[0][0]]) - 5) / 75, 0, 1)
        if thumbs:
            curls[2] = np.clip((86 - thumbs[0][0]) / 55, 0, 1)
        pose = np.array([swing, np.clip(bend, 0, 130), *curls])
        if self.stereo:
            positions = depth_landmarks(points, depth, frame.shape[1::-1], self.stereo.intrinsics)
            if self.front.reference is None:
                try:
                    self.front.calibrate(positions, LOWERED_POSE_DEG)
                except ValueError:
                    return None
            source = self.stereo.frames[index]
            if self.front.stamp == source:
                return self.pose
            self.front.observe(positions, source)
            if self.front.stamp != source:
                return None
            pose[1] = self.front.pose["elbow_x"]
            pose = np.append(pose, self.front.pose["shoulder_y"])
        self.pose = pose if self.pose is None else .65 * previous + .35 * pose
        return self.pose


class VideoTwin:
    def __init__(self, p):
        from aurora.simulation.interactive.arm_control import AuroraArm, build_joint_index_map
        from aurora.simulation.model.robot_model import SIM_DIR, load_left_arm

        self.p = p
        self.arm = AuroraArm()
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
        from aurora.simulation.model.joint_limits import finger_joint_angles_rad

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
        for curl, group in ((thumb, ("thumb",)), (front, ("index", "middle")), (back, ("ring", "pinky"))):
            for name, value in finger_joint_angles_rad(curl).items():
                if name.startswith(group):
                    p.resetJointState(self.body, self.joints[name], value)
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
            tracker = VideoTracker(StereoReplay.open(path))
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
            video.release()
            if writer is not None:
                writer.release()
            if p.isConnected():
                p.disconnect()
            cv2.destroyAllWindows()
