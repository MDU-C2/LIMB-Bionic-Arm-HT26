# Majd
"""Independent, read-only return-to-mark checks with two AprilTags and OAK-D."""

import csv
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import numpy as np

from aurora.paths import REPOSITORY_ROOT
from aurora.robot.can_protocol import AXES, from_can_angle
from aurora.sensors.camera.oak_geometry import camera_xyz, depth_at
from aurora.sensors.camera.rgb_arm_pose import MEASURED_AXES, POSE_AGE


def camera_deltas(measured, controller, fresh):
    if not fresh or not measured:
        return {}
    return {key: measured[key] - controller[key] for key in MEASURED_AXES
            if key in measured and key in controller and np.isfinite(measured[key] - controller[key])}


def tag_vector(detector, image, depth, intrinsics):
    """Vector (mm) from tag 0 on the fixture to tag 1 on the wrist."""
    if depth is None:
        return None
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return None
    labels = ids.ravel().tolist()
    if any(labels.count(k) != 1 for k in (0, 1)):
        return None
    centers = [corners[labels.index(k)].reshape(4, 2).mean(axis=0) for k in (0, 1)]
    points = []
    height, width = image.shape[:2]
    for x, y in centers:
        # Round only the lookup in the depth raster. Retain the subpixel
        # marker centre for projection through the RGB intrinsics.
        z = depth_at(depth, round(float(x)), round(float(y)), width, height, np)
        if z is None:
            return None
        points.append(np.asarray(camera_xyz([float(x), float(y), z], intrinsics)))
    if not np.isfinite(points).all():
        return None
    return (points[1] - points[0]) * 1000.


class ReturnCheck:
    def __init__(self, cv2, path=None):
        aruco = cv2.aruco
        self.detector = aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11))
        self.path = Path(path) if path else (
            REPOSITORY_ROOT / "outputs" / "reference-checks" / f"returns-{uuid4().hex[:12]}.csv")
        self.samples = deque(maxlen=5)
        self.last = -float("inf")
        self.reference = None
        self.trials = 0

    def observe(self, image, depth, intrinsics, stamp):
        if stamp - self.last < .12:
            return
        if stamp - self.last >= POSE_AGE:
            self.samples.clear()
        self.last = stamp
        vector = tag_vector(self.detector, image, depth, intrinsics)
        if vector is None:
            self.samples.clear()
        else:
            self.samples.append(vector)

    def center(self, now):
        if len(self.samples) < 5 or not 0 <= now - self.last < POSE_AGE:
            return None
        return np.median(self.samples, axis=0)

    def label(self, now):
        center = self.center(now)
        if center is None:
            return "Waiting for tags 0 (fixed) and 1 (wrist) with depth"
        if self.reference is None:
            return "Ready to capture the physical reference"
        delta = np.linalg.norm(center - self.reference)
        return f"Wrist tag {delta:.1f} mm from reference   •   {self.trials} return checks"

    def record(self, now, readings):
        center = self.center(now)
        if center is None:
            raise ValueError("Keep both tags visible for five fresh depth samples.")
        reference = self.reference if self.reference is not None else center
        spread = max(np.linalg.norm(v - center) for v in self.samples)
        angles = {k: round(from_can_angle(k, entry["angle"]), 4)
                  for k, (entry, stamp) in readings.items() if k in AXES
                  and 0 <= now - stamp < POSE_AGE and abs(stamp - self.last) <= .2}
        row = dict(time_utc=datetime.now(timezone.utc).isoformat(),
                   sample="baseline" if self.reference is None else self.trials + 1,
                   distance_mm=round(float(np.linalg.norm(center - reference)), 2),
                   spread_mm=round(float(spread), 2))
        row.update({name: round(float(value), 2)
                    for name, value in zip(("x_mm", "y_mm", "z_mm"), center, strict=True)})
        row.update({key + "_deg": angles.get(key, "") for key in AXES})
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open("a", encoding="utf-8", newline="") as file:
            table = csv.DictWriter(file, fieldnames=row)
            if file.tell() == 0:
                table.writeheader()
            table.writerow(row)
        if self.reference is None:
            self.reference = center
        else:
            self.trials += 1
        self.samples.clear()
        return row
