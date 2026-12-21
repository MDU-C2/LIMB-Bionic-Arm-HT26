"""Export an arm estimate at each IMU or camera event."""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..load_preprocessed import load_trial
from .arm_ekf import ArmEKF
from .calibration import (
    IMU_SEGMENTS, JOINTS, MAX_CAMERA_GAP_S, MAX_IMU_AGE_S,
    camera_points, fit_arm, imu_orientation, read_frames, unit,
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


def replay(events, lengths, fits, *, imu_weight, camera_weight, ekf_settings=None, ekf_swing_gain=None):
    last_camera = -np.inf
    last_imu = [None, None]
    shoulder = None
    directions = None
    ekf = None
    previous_time = None
    for event in events:
        if event.source != "camera" and event.source not in IMU_SEGMENTS:
            continue
        time = event.time_s
        if time - last_camera > MAX_CAMERA_GAP_S:
            shoulder = directions = None
            ekf = None
        if ekf is not None:
            ekf.advance_time(time - previous_time)
        previous_time = time

        measured = None
        update = "unavailable"
        if event.source == "camera":
            measured = camera_points(event)
            if measured is not None:
                if ekf_settings is not None:
                    if ekf is None:
                        ekf = ArmEKF(lengths, measured, **ekf_settings)
                    else:
                        ekf.correct(measured)
                else:
                    observed = unit(np.diff(measured, axis=0))
                    if directions is None:
                        shoulder = measured[0].copy()
                        directions = observed
                    else:
                        shoulder += camera_weight * (measured[0] - shoulder)
                        directions = unit((1 - camera_weight) * directions + camera_weight * observed)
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
                    rotation = (camera_orientation * previous[1].inv() if ekf_swing_gain is None
                                else segment_swing(previous[1], camera_orientation, local, ekf_swing_gain))
                    ekf.predict_rotation(i, rotation)
                    update = "imu"
                elif has_delta and directions is not None:
                    delta = camera_orientation.apply(local) - previous[1].apply(local)
                    directions[i] = unit(directions[i] + imu_weight * delta)
                    update = "imu"

        fresh = all(sample is not None and time - sample[0] <= MAX_IMU_AGE_S for sample in last_imu)
        estimate = None
        if (directions is not None or ekf is not None) and (update == "camera" or fresh):
            if ekf is not None:
                estimate, _ = ekf.measurement()
            else:
                estimate = np.vstack([shoulder, shoulder + np.cumsum(lengths[:, None] * directions, axis=0)])
            if update == "unavailable":
                update = "held"
        else:
            update = "unavailable"
            shoulder = directions = None
            ekf = None
        yield event, update, measured, estimate


def write_estimates(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    counts = dict(camera=0, imu=0, held=0, unavailable=0)
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["time_s", "timestamp_ns", "source", "update", "valid", *(
            f"{series}_{joint}_{axis}_m" for series in ("camera", "fused")
            for joint in JOINTS for axis in "xyz"
        )])
        for event, update, camera, fused in rows:
            counts[update] += 1
            writer.writerow([event.time_s, event.timestamp_ns, event.source, update, int(fused is not None),
                             *([None] * 9 if camera is None else camera.ravel()),
                             *([None] * 9 if fused is None else fused.ravel())])
    return counts


def estimate_trial(subject, trial_id, fit, upper_arm_fit, output, *, processed_root=None,
                   imu_weight=0.5, camera_weight=1.0, ekf_settings=None, ekf_swing_gain=None,
                   allow_preview_self_calibration=False):
    trial = load_trial(subject, trial_id, processed_root=processed_root)
    if not allow_preview_self_calibration and any(
        load_trial(subject, name, processed_root=processed_root).events_path == trial.events_path
        for name in (*fit, *upper_arm_fit)
    ):
        raise ValueError("Calibration and replay trials must be separate")
    frames = [read_frames(subject, name, processed_root) for name in fit]
    upper = [read_frames(subject, name, processed_root) for name in upper_arm_fit]
    lengths, fits = fit_arm(frames, upper)
    return write_estimates(output, replay(
        trial.iter_events(), lengths, fits, imu_weight=imu_weight, camera_weight=camera_weight,
        ekf_settings=ekf_settings, ekf_swing_gain=ekf_swing_gain,
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("subject")
    parser.add_argument("trial")
    parser.add_argument("--fit", nargs="+", required=True, metavar="TRIAL")
    parser.add_argument("--upper-arm-fit", nargs="+", metavar="TRIAL")
    parser.add_argument("--processed-root", type=Path)
    parser.add_argument("--camera-weight", type=float, default=1.0)
    parser.add_argument("--imu-weight", type=float, default=0.5)
    parser.add_argument("--ekf", action="store_true", help="Use the kinematic arm EKF")
    parser.add_argument("--ekf-swing-gain", type=float,
                        help="Use only segment-axis swing with this gain in [0, 1]")
    parser.add_argument("--camera-noise-m", type=float, default=DEFAULT_EKF_SETTINGS["camera_noise_m"])
    parser.add_argument("--shoulder-walk", type=float, default=DEFAULT_EKF_SETTINGS["shoulder_walk"],
                        help="Free shoulder process standard deviation in m/sqrt(s)")
    parser.add_argument("--free-shoulder", action="store_true",
                        help="Allow the EKF to jointly estimate shoulder position")
    parser.add_argument("--direction-walk", type=float, default=DEFAULT_EKF_SETTINGS["direction_walk"],
                        help="Segment direction process standard deviation per sqrt(s)")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.camera_weight <= 1 or not 0 <= args.imu_weight <= 1:
        parser.error("camera weight must be in (0, 1] and IMU weight in [0, 1]")
    if args.ekf_swing_gain is not None and (not args.ekf or not 0 <= args.ekf_swing_gain <= 1):
        parser.error("EKF swing gain requires --ekf and must be in [0, 1]")
    settings = None
    if args.ekf:
        settings = dict(camera_noise_m=args.camera_noise_m, shoulder_walk=args.shoulder_walk,
                        direction_walk=args.direction_walk)
        if not all(np.isfinite(value) and value > 0 for value in settings.values()):
            parser.error("EKF noise settings must be finite and positive")
        settings["anchor_shoulder"] = not args.free_shoulder
    try:
        counts = estimate_trial(
            args.subject, args.trial, args.fit, args.upper_arm_fit or [], args.output,
            processed_root=args.processed_root, imu_weight=args.imu_weight,
            camera_weight=args.camera_weight, ekf_settings=settings, ekf_swing_gain=args.ekf_swing_gain,
        )
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(", ".join(f"{count} {kind}" for kind, count in counts.items()))


if __name__ == "__main__":
    main()
