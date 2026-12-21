# Jonas Gerne, Majd
"""Export an EKF trajectory with timed events and uniformly sampled segments."""

import csv

import numpy as np

from aurora.simulation.pose_mapping import CameraArmMapper

from .calibration import JOINTS, MAX_CAMERA_GAP_S, fit_arm
from .event_replay import DEFAULT_EKF_SETTINGS, replay, write_estimates

POSITION_COLUMNS = [f"fused_{joint}_{axis}_m" for joint in JOINTS for axis in "xyz"]
SAMPLE_RATE_HZ = 30


def valid_segments(events_path):
    with events_path.open(encoding="utf-8", newline="") as file:
        samples = []
        for row in csv.DictReader(file):
            time = float(row["time_s"])
            valid = row["valid"] == "1"
            if samples and (not valid or time - samples[-1][0] > MAX_CAMERA_GAP_S):
                yield np.asarray(samples)
                samples = []
            if valid:
                sample = [time, *(float(row[key]) for key in POSITION_COLUMNS)]
                if samples and samples[-1][0] == time:
                    samples[-1] = sample
                else:
                    samples.append(sample)
        if samples:
            yield np.asarray(samples)


def write_uniform(events_path, output):
    segments = []
    with output.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["segment", "time_s", *POSITION_COLUMNS])
        for samples in valid_segments(events_path):
            if len(samples) < 2:
                continue
            start, end = samples[[0, -1], 0]
            count = max(2, round((end - start) * SAMPLE_RATE_HZ) + 1)
            grid = np.linspace(start, end, count)
            points = np.column_stack(
                [np.interp(grid, samples[:, 0], column) for column in samples[:, 1:].T]
            )
            index = len(segments) + 1
            writer.writerows(
                (index, time, *point) for time, point in zip(grid, points, strict=True)
            )
            playable = None
            if count >= 10:
                mapper = CameraArmMapper()
                # OAK-D keypoints use Z toward the lens. The DMP mapper expects positive depth.
                poses = points.reshape(-1, 3, 3) * [1, 1, -1]
                angles = [mapper.calculate_metric(*pose) for pose in poses]
                if all(row is not None for row in angles):
                    playable = f"segment_{index:03d}"
                    folder = output.parent / playable
                    folder.mkdir()
                    q = np.asarray(angles)
                    np.savez(
                        folder / "angles.npz", time_s=grid, elbow_rad=q[:, 0], shoulder_rad=q[:, 1:]
                    )
            segments.append(
                {
                    "playback": playable,
                    "segment": index,
                    "start_s": float(start),
                    "end_s": float(end),
                    "samples": count,
                    "dt_s": float((end - start) / (count - 1)),
                }
            )
    return segments


def export_arm(trial, destination):
    """Fit on this trial for visualization only. Preserve gaps and the recorded clock."""
    lengths, fits = fit_arm(trial)
    events = destination / "trajectory_events.csv"
    rows = replay(
        trial.iter_events(),
        lengths,
        fits,
        ekf_settings=DEFAULT_EKF_SETTINGS,
        ekf_swing_gain=0.5,
    )
    counts = write_estimates(events, rows)
    segments = write_uniform(events, destination / "trajectory_uniform.csv")
    if not segments:
        raise ValueError("No usable trajectory segments")
    return {
        "updates": counts,
        "segments": segments,
        "calibration": "same trial, preview only",
        "frame": "camera_xyz_m",
        "lengths_m": lengths.tolist(),
        "ekf": {**DEFAULT_EKF_SETTINGS, "anchor_shoulder": True, "swing_gain": 0.5},
    }
