# Jonas Gerne, Majd
"""Export an arm estimate at each IMU or camera event."""

import csv

import numpy as np
from scipy.spatial.transform import Rotation

from .arm_ekf import ArmEKF
from .calibration import (
    IMU_SEGMENTS,
    JOINTS,
    MAX_CAMERA_GAP_S,
    MAX_IMU_AGE_S,
    camera_points,
    imu_orientation,
    unit,
)

DEFAULT_EKF_SETTINGS = dict(camera_noise_m=0.025, shoulder_walk=0.06, direction_walk=0.25)


def segment_swing(previous, current, local_direction, gain):
    """Keep the rotation that changes the segment axis, without axial twist."""
    start = previous.apply(local_direction)
    end = current.apply(local_direction)
    axis = np.cross(start, end)
    sine = np.linalg.norm(axis)
    cosine = np.clip(start @ end, -1.0, 1.0)
    if sine < 1e-12:
        if cosine >= 0:
            return Rotation.identity()
        axis = np.cross(start, np.eye(3)[np.argmin(np.abs(start))])
    return Rotation.from_rotvec(unit(axis) * np.arctan2(sine, cosine) * gain)


def replay(events, lengths, fits, *, ekf_settings, ekf_swing_gain):
    last_camera = -np.inf
    last_imu = [None, None]
    ekf = None
    previous_time = None
    for event in events:
        if event.source != "camera" and event.source not in IMU_SEGMENTS:
            continue
        time = event.time_s
        if time - last_camera > MAX_CAMERA_GAP_S:
            ekf = None
        if ekf is not None:
            ekf.advance_time(time - previous_time)
        previous_time = time

        measured = None
        update = "unavailable"
        if event.source == "camera":
            measured = camera_points(event)
            if measured is not None:
                if ekf is None:
                    ekf = ArmEKF(lengths, measured, **ekf_settings)
                else:
                    ekf.correct(measured)
                last_camera = time
                update = "camera"
        else:
            i = IMU_SEGMENTS[event.source]
            orientation = imu_orientation(event)
            previous = last_imu[i]
            last_imu[i] = None
            if orientation is not None:
                alignment, local = fits[i]
                camera_orientation = alignment * orientation
                last_imu[i] = (time, camera_orientation)
                has_delta = previous is not None and time - previous[0] <= MAX_IMU_AGE_S
                if has_delta and ekf is not None:
                    rotation = segment_swing(previous[1], camera_orientation, local, ekf_swing_gain)
                    ekf.predict_rotation(i, rotation)
                    update = "imu"

        fresh = all(sample is not None and time - sample[0] <= MAX_IMU_AGE_S for sample in last_imu)
        estimate = None
        if ekf is not None and (update == "camera" or fresh):
            estimate, _ = ekf.measurement()
            if update == "unavailable":
                update = "held"
        else:
            update = "unavailable"
            ekf = None
        yield event, update, measured, estimate


def write_estimates(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    counts = dict(camera=0, imu=0, held=0, unavailable=0)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                "time_s",
                "timestamp_ns",
                "source",
                "update",
                "valid",
                *(
                    f"{series}_{joint}_{axis}_m"
                    for series in ("camera", "fused")
                    for joint in JOINTS
                    for axis in "xyz"
                ),
            ]
        )
        for event, update, camera, fused in rows:
            counts[update] += 1
            writer.writerow(
                [
                    event.time_s,
                    event.timestamp_ns,
                    event.source,
                    update,
                    int(fused is not None),
                    *([None] * 9 if camera is None else camera.ravel()),
                    *([None] * 9 if fused is None else fused.ravel()),
                ]
            )
    return counts
