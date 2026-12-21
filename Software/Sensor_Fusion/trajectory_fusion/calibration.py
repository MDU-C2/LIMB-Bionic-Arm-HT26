"""Fit IMU segment directions to the camera reference frame."""

import json

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..load_preprocessed import load_trial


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
    if (not event.valid or not arm.get("valid") or not arm.get("shoulder_measurement_valid")
            or arm.get("shoulder_substituted") or arm.get("shoulder_bounded")):
        return None
    points = np.array([arm[joint] for joint in JOINTS], dtype=float)
    if (points.shape == (3, 3) and np.isfinite(points).all()
            and np.all(np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9)):
        return points
    return None


def read_frames(subject, trial_id, processed_root):
    trial = load_trial(subject, trial_id, processed_root=processed_root)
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
        raise ValueError(f"{trial_id} has too few overlapping camera and IMU frames")
    times, points, rotations = zip(*frames)
    return np.array(times), np.array(points), np.array(rotations)


def preview_calibration(subject, trial, trials, processed_root):
    """Choose calibration trials without mixing known mounting sessions."""
    trial_id = trial.split("_", 1)[0]
    forearm = [name for name in ("T013", "T014", "T016", "T017") if name != trial_id]
    upper = [name for name in ("T010", "T011", "T012") if name != trial_id]
    available = [name.split("_", 1)[0] for name in trials]
    if (subject == "S100" and "_20261126_" in trial
            and all(available.count(name) == 1 for name in (*forearm, *upper))):
        return forearm, upper

    recordings = processed_root.parent / "recordings" / subject

    def mounting_session(name):
        try:
            metadata = json.loads((recordings / name / "trial.json").read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            return None
        return metadata.get("mounting_session_id") if isinstance(metadata, dict) else None

    session = mounting_session(trial)
    if not session:
        return [trial], []
    selected_index = trials.index(trial)
    nearby = sorted(enumerate(trials), key=lambda item: abs(item[0] - selected_index))
    calibration = []
    for _, name in nearby:
        if name == trial or mounting_session(name) != session:
            continue
        try:
            read_frames(subject, name, processed_root)
        except (OSError, ValueError):
            continue
        calibration.append(name)
        if len(calibration) == 3:
            break
    return calibration or [trial], []


def fit_segment(rotations, target):
    """Fit a sensor-local segment direction and an effective camera alignment."""
    def direction(params):
        azimuth, elevation = params[3:]
        return np.array([np.cos(elevation) * np.cos(azimuth),
                         np.cos(elevation) * np.sin(azimuth), np.sin(elevation)])

    def residual(params):
        predicted = Rotation.from_rotvec(params[:3]).apply(rotations @ direction(params))
        return (predicted - target).ravel()

    starts = [(0, 0), (np.pi, 0), (np.pi / 2, 0), (-np.pi / 2, 0),
              (0, np.pi / 2), (0, -np.pi / 2)]
    best = min((least_squares(residual, [0, 0, 0, *start], max_nfev=150)
                for start in starts), key=lambda result: result.cost)
    return Rotation.from_rotvec(best.x[:3]), direction(best.x)


def fit_arm(frames, upper_arm_frames=None):
    points = np.concatenate([frame[1] for frame in frames])
    rotations = np.concatenate([frame[2] for frame in frames])
    segments = np.diff(points, axis=1)
    lengths = np.median(np.linalg.norm(segments, axis=-1), axis=0)
    fits = [fit_segment(rotations[:, i], unit(segments[:, i])) for i in range(2)]
    if upper_arm_frames:
        upper_points = np.concatenate([frame[1] for frame in upper_arm_frames])
        upper_rotations = np.concatenate([frame[2][:, 0] for frame in upper_arm_frames])
        fits[0] = fit_segment(upper_rotations, unit(upper_points[:, 1] - upper_points[:, 0]))
    return lengths, fits
