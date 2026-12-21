# Majd
"""Estimate forward arm motion from matched OAK-D depth and robot RGB landmarks."""

from collections import deque
from math import acos, atan2, degrees, exp

import numpy as np

from aurora.sensors.camera.oak_geometry import camera_xyz, depth_at
from aurora.sensors.camera.rgb_arm_pose import POSE_AGE, signed_delta


def depth_landmarks(points, depth_frame, frame_size, intrinsics):
    if depth_frame is None:
        return None
    width, height = frame_size
    positions = []
    for x, y in points[:3]:
        x, y = round(float(x)), round(float(y))
        if not (0 <= x < width and 0 <= y < height):
            return None
        distance = depth_at(depth_frame, x, y, width, height, np)
        if distance is None:
            return None
        positions.append(camera_xyz([x, y, distance], intrinsics))
    return np.asarray(positions)


def angles_and_lengths(positions):
    if positions is None or positions.shape != (3, 3) or not np.isfinite(positions).all():
        return None
    upper, forearm = np.diff(positions, axis=0)
    lengths = np.linalg.norm((upper, forearm), axis=1)
    if np.any((lengths < .12) | (lengths > .52)):
        return None
    # Camera coordinates have Y up and Z toward the lens. Model shoulder Y
    # increases as the arm lowers, so a forward lift decreases its value.
    shoulder = 90 - degrees(atan2(upper[2], -upper[1]))
    elbow = degrees(acos(float(np.clip(np.dot(upper, forearm) / np.prod(lengths), -1, 1))))
    return {"shoulder_y": shoulder, "elbow_x": elbow}, lengths


class FrontArmPose:
    def __init__(self, mode="performance"):
        self.mode = mode
        self.history = deque(maxlen=3)
        self.display_pose = None
        self.reference = None
        self.lengths = None
        self.offset = None
        self.pose = self.stamp = None

    def calibrate(self, positions, simulator_reference):
        result = angles_and_lengths(positions)
        if result is None:
            raise ValueError("Wait for matched depth on the shoulder, elbow and wrist.")
        angles, self.lengths = result
        self.display_pose = None
        self.history.clear()
        self.reference = angles
        self.offset = {axis: simulator_reference[axis] for axis in angles}
        self.pose = self.stamp = None

    def observe(self, positions, stamp):
        if self.reference is None or (self.stamp is not None and stamp <= self.stamp):
            return
        result = angles_and_lengths(positions)
        if result is None:
            return
        angles, lengths = result
        # Compare with this session's measured links, independent of CAD or motor limits.
        tolerance = {"performance": .27, "balanced": .20, "high-accuracy": .16}[self.mode]
        if np.any(abs(lengths / self.lengths - 1) > tolerance):
            return
        self.pose = {
            axis: self.offset[axis] + signed_delta(angle, self.reference[axis])
            for axis, angle in angles.items()
        }
        # Preserve raw pose for motion checks. Never refresh the timestamp on a rejected sample.
        dt = stamp - self.stamp if self.stamp is not None else POSE_AGE
        if dt >= POSE_AGE or self.mode == "performance":
            self.history.clear()
            self.display_pose = self.pose.copy()
        self.history.append(self.pose)
        if len(self.history) > 1:
            tau = .12 if self.mode == "balanced" else .23
            for key, value in self.pose.items():
                previous = self.display_pose[key]
                median = float(np.median([item[key] for item in self.history]))
                motion = np.clip((abs(median - previous) - 2.) / 6., 0., 1.)
                alpha = 1 - exp(-dt / tau) * (1 - motion)
                target = median + motion * (value - median)
                self.display_pose[key] = previous + float(alpha) * (target - previous)
        self.stamp = stamp

    def fresh(self, now):
        return self.stamp is not None and 0 <= now - self.stamp < POSE_AGE
