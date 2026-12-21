# Jonas Gerne, Majd
"""Fit IMU segment directions to the camera reference frame."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINTS = ("shoulder", "elbow", "wrist")
IMU_SEGMENTS = {"imu_sensor_1": 0, "imu_sensor_0": 1}
MAX_IMU_AGE_S = 0.05
MAX_CAMERA_GAP_S = 0.5


def unit(vectors):
    return vectors / np.maximum(np.linalg.norm(vectors, axis=-1, keepdims=True), 1e-9)


def imu_orientation(event):
    q = event.state.get("orientation_quat")
    if not event.valid or not event.state.get("orientation_valid") or q is None:
        return None
    quaternion = np.asarray(q, dtype=float)
    if quaternion.shape != (4,) or not np.isfinite(quaternion).all() or not np.any(quaternion):
        return None
    return Rotation.from_quat(quaternion[[1, 2, 3, 0]])


def camera_points(event):
    arm = event.state.get("arm", {})
    if (
        not event.valid
        or not arm.get("valid")
        or not arm.get("shoulder_measurement_valid")
        or arm.get("shoulder_rejected")
        or arm.get("shoulder_substituted")
        or arm.get("shoulder_bounded")
    ):
        return None
    points = np.array([arm[joint] for joint in JOINTS], dtype=float)
    if (
        points.shape == (3, 3)
        and np.isfinite(points).all()
        and np.all(np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9)
    ):
        return points
    return None


def read_frames(trial):
    latest = [None, None]
    frames = []
    for event in trial.iter_events():
        if event.source in IMU_SEGMENTS:
            orientation = imu_orientation(event)
            latest[IMU_SEGMENTS[event.source]] = (
                None if orientation is None else (event.time_s, orientation.as_matrix())
            )
        elif event.source == "camera":
            if any(sample is None or event.time_s - sample[0] > MAX_IMU_AGE_S for sample in latest):
                continue
            points = camera_points(event)
            if points is not None:
                frames.append((event.time_s, points, [sample[1] for sample in latest]))
    if len(frames) < 6:
        raise ValueError(
            f"{trial.events_path.parent.name} has too few overlapping camera and IMU frames"
        )
    times, points, rotations = zip(*frames, strict=True)
    return np.array(times), np.array(points), np.array(rotations)


def fit_segment(rotations, target):
    """Fit a sensor-local segment direction and an effective camera alignment."""

    def direction(params):
        azimuth, elevation = params[3:]
        return np.array(
            [
                np.cos(elevation) * np.cos(azimuth),
                np.cos(elevation) * np.sin(azimuth),
                np.sin(elevation),
            ]
        )

    def residual(params):
        predicted = Rotation.from_rotvec(params[:3]).apply(rotations @ direction(params))
        return (predicted - target).ravel()

    starts = [(0, 0), (np.pi, 0), (np.pi / 2, 0), (-np.pi / 2, 0), (0, np.pi / 2), (0, -np.pi / 2)]
    best = min(
        (least_squares(residual, [0, 0, 0, *start], max_nfev=150) for start in starts),
        key=lambda result: result.cost,
    )
    return Rotation.from_rotvec(best.x[:3]), direction(best.x)


def fit_arm(trial):
    _, points, rotations = read_frames(trial)
    segments = np.diff(points, axis=1)
    lengths = np.median(np.linalg.norm(segments, axis=-1), axis=0)
    fits = [fit_segment(rotations[:, i], unit(segments[:, i])) for i in range(2)]
    return lengths, fits
