# Majd, Christian
"""Shared visual observations for live and recorded robot frames."""

from time import monotonic

import cv2
import numpy as np

from aurora.sensors.camera.cup_detection import add_cup_tracking, draw_cups
from aurora.sensors.camera.front_arm_pose import depth_landmarks
from aurora.sensors.camera.rgb_arm_pose import robot_geometry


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


class RobotOverlay:
    """Track visible fingers and cups independently of the arm depth estimate."""

    def __init__(self, detector, pool=None):
        self.detector = detector
        self.pool = pool
        self.job = None
        self.latest = (-float("inf"), [], None)
        self.curls = None
        self.cup = None
        self.status = ""

    def _detect(self, raw, shoulder, depth, intrinsics, stamp):
        cups = self.detector.detect(raw)
        offset = None
        if shoulder is not None and depth is not None and len(cups) == 1:
            offset = cup_offset(shoulder, cups[0], depth, raw.shape[1::-1], intrinsics)
        return stamp, cups, offset

    def update(self, raw, image, depth, intrinsics):
        layout = robot_geometry(cv2, raw)
        points = layout[1] if layout is not None else None
        # Both detectors must sample the original pixels before drawing.
        outline = hand_outline(raw, points) if points is not None else None
        observation = {}
        self.cup = None
        if self.pool is None:
            add_cup_tracking(raw, image, observation, self.detector, cv2, mirrored=False)
            cups = observation["cup_detections"]
        else:
            # Preview only. Never feed cached detections to the pickup gate.
            now = monotonic()
            if self.job is not None and self.job.done():
                self.latest = self.job.result()
                self.job = None
            if self.job is None:
                shoulder = points[0] if points is not None else None
                self.job = self.pool.submit(self._detect, raw.copy(), shoulder,
                                            depth.copy() if depth is not None else None, intrinsics, now)
            stamp, cups, offset = self.latest
            if now - stamp >= .5:
                cups = []
            elif points is not None and depth is not None:
                self.cup = offset
            draw_cups(image, cups, cv2)
        visible = 0
        if outline is not None:
            draw_tracking(image, points, outline)
            _, fingers, _, thumbs = outline
            visible = len(fingers) + len(thumbs)
            if visible:
                previous = self.curls
                curls = previous.copy() if previous is not None else np.zeros(3)
                # The side view often combines several fingers into one silhouette.
                if fingers:
                    extremes = np.array([fingers[-1][0], fingers[0][0]])
                    curls[:2] = np.clip((extremes - 5) / 75, 0, 1)
                if thumbs:
                    curls[2] = np.clip((86 - thumbs[0][0]) / 55, 0, 1)
                self.curls = curls if previous is None else .65 * previous + .35 * curls
            if self.pool is None and len(cups) == 1 and depth is not None:
                self.cup = cup_offset(points[0], cups[0], depth, raw.shape[1::-1], intrinsics)
        self.status = f"Finger traces: {visible} | Cups: {len(cups)}"
        if self.cup is not None:
            self.status += " (depth estimate)"
        return points, observation


def cup_offset(shoulder, detection, depth, size, intrinsics):
    """Approximate cup centre relative to the shoulder in the front-view scene."""
    left, top, right, bottom = detection["bbox_xyxy"]
    center = ((left + right) / 2, (top + bottom) / 2)
    positions = depth_landmarks((shoulder, center), depth, size, intrinsics)
    if positions is None:
        return None
    x, y, z = positions[1] - positions[0]
    return np.array([x, -z, y])


class CupMarker:
    """A visual marker only. Its position never enters the motor command path."""

    def __init__(self, p, shoulder):
        self.p = p
        self.shoulder = np.asarray(shoulder)
        from aurora.simulation.dmp.table_settings import CUP_DIAMETER_CM, CUP_HEIGHT_CM

        self.visual = p.createVisualShape(p.GEOM_CYLINDER, radius=CUP_DIAMETER_CM / 200,
                                          length=CUP_HEIGHT_CM / 100,
                                          rgbaColor=(.12, .62, .96, 1))
        self.body = None

    def update(self, offset):
        if offset is None:
            if self.body is not None:
                self.p.removeBody(self.body)
                self.body = None
            return
        position = self.shoulder + offset
        if self.body is None:
            self.body = self.p.createMultiBody(baseMass=0, baseVisualShapeIndex=self.visual,
                                               basePosition=position)
        else:
            self.p.resetBasePositionAndOrientation(self.body, position, (0, 0, 0, 1))


def show_fingers(p, body, joints, curls):
    from aurora.simulation.model.joint_limits import finger_joint_angles_rad

    front, back, thumb = curls
    for curl, group in ((thumb, ("thumb",)), (front, ("index", "middle")), (back, ("ring", "pinky"))):
        for name, value in finger_joint_angles_rad(curl).items():
            if name.startswith(group):
                p.resetJointState(body, joints[name], value)
