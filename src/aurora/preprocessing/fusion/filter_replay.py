# Antonia Sofia Juric, Majd
"""Replay recorded camera and IMU CSVs without accessing hardware."""

import bisect
import csv
import json
from pathlib import Path

import numpy as np

from .filters import ComplementaryFilter, ExtendedKalmanFilter


def export_filters(trial_dir: Path, destination: Path) -> dict:
    """Replay processed streams through complementary and EKF filters."""

    def read_rows(path):
        if not path.is_file():
            return []
        with path.open(newline="", encoding="utf-8-sig") as stream:
            return list(csv.DictReader(stream))

    def timestamp(row):
        try:
            return int(row["timestamp_ns"])
        except (KeyError, TypeError, ValueError):
            return None

    def object_field(value):
        try:
            decoded = json.loads(value) if isinstance(value, str) else value
        except json.JSONDecodeError:
            return {}
        return decoded if isinstance(decoded, dict) else {}

    def number(value):
        try:
            value = float(value)
        except (TypeError, ValueError):
            return None
        return value if np.isfinite(value) else None

    def as_bool(value):
        return value is True or str(value).strip().lower() in ("true", "1", "yes")

    def vector(value, names):
        try:
            values = json.loads(value) if isinstance(value, str) else value
        except json.JSONDecodeError:
            values = None
        if not isinstance(values, (list, tuple)) or len(values) != len(names):
            values = (None,) * len(names)
        return {name: number(item) for name, item in zip(names, values, strict=True)}

    camera = sorted(
        (
            (timestamp(row), row)
            for row in read_rows(trial_dir / "camera_processed.csv")
            if timestamp(row) is not None
        ),
        key=lambda item: item[0],
    )
    if not camera:
        raise ValueError(f"No camera_processed.csv rows in {trial_dir}")

    imu = {}
    for sensor in (0, 1):
        paired = sorted(
            (
                (timestamp(row), row)
                for row in read_rows(trial_dir / f"imu_sensor_{sensor}_processed.csv")
                if timestamp(row) is not None
            ),
            key=lambda item: item[0],
        )
        imu[sensor] = ([item[0] for item in paired], [item[1] for item in paired])

    # Sensor 0 is mounted on the forearm/wrist; sensor 1 is on the upper arm.
    # The filters are kept as-is; this replay converts preprocessing units at
    # the boundary and passes the recorded time interval explicitly.
    filter_context = {}
    for sensor, camera_joint in ((0, "wrist"), (1, "elbow")):
        times, sensor_rows = imu[sensor]
        if not times:
            continue
        filter_context[sensor] = {
            "camera_joint": camera_joint,
            "times": times,
            "rows": sensor_rows,
            "index": 0,
            "last_imu_ns": None,
            "filters": {},
            "updates": 0,
        }

    if not filter_context:
        raise ValueError("No processed IMU samples")
    columns = ["timestamp_ns", "time_s", "camera_arm_valid"]
    for joint in ("shoulder", "elbow", "wrist"):
        columns.extend(f"camera_{joint}_{axis}_m" for axis in ("x", "y", "z"))
    columns.extend(
        (
            "camera_elbow_angle_deg",
            "camera_shoulder_flexion_deg",
            "camera_shoulder_abduction_deg",
            "camera_shoulder_rotation_proxy_deg",
        )
    )
    for sensor in filter_context:
        for algorithm in ("complementary", "ekf"):
            prefix = f"{algorithm}_sensor{sensor}"
            columns.extend(f"{prefix}_position_mm_{axis}" for axis in "xyz")
            columns.extend(f"{prefix}_velocity_mm_s_{axis}" for axis in "xyz")
            columns.extend(f"{prefix}_orientation_{axis}" for axis in "wxyz")

    first_time = camera[0][0]
    output = []
    for camera_time, camera_row in camera:
        arm = object_field(camera_row.get("arm"))
        arm_valid = str(arm.get("valid", "")).lower() in ("true", "1")
        row = {
            "timestamp_ns": camera_time,
            "time_s": (camera_time - first_time) * 1e-9,
            "camera_arm_valid": arm_valid,
        }
        for joint in ("shoulder", "elbow", "wrist"):
            coords = vector(
                arm.get(joint) if arm_valid else None,
                (f"camera_{joint}_x_m", f"camera_{joint}_y_m", f"camera_{joint}_z_m"),
            )
            row.update(coords)
        angles = arm.get("shoulder_angles") if arm_valid else {}
        if not isinstance(angles, dict):
            angles = {}
        row["camera_elbow_angle_deg"] = number(arm.get("elbow_angle")) if arm_valid else None
        for name in ("shoulder_flexion", "shoulder_abduction", "shoulder_rotation_proxy"):
            row[f"camera_{name}_deg"] = number(angles.get(name))

        for sensor, context in filter_context.items():
            times, sensor_rows = context["times"], context["rows"]
            if not context["filters"] and arm_valid:
                # Initialize at the first valid camera point with the latest
                # preprocessing orientation available at that time.
                index = bisect.bisect_right(times, camera_time) - 1
                orientation = None
                if (
                    index >= 0
                    and as_bool(sensor_rows[index].get("valid"))
                    and as_bool(sensor_rows[index].get("orientation_valid"))
                ):
                    q_values = vector(
                        sensor_rows[index].get("orientation_quat"), ("w", "x", "y", "z")
                    )
                    if all(q_values.get(axis) is not None for axis in "wxyz"):
                        q = np.asarray([q_values[axis] for axis in "wxyz"], dtype=float)
                        norm = np.linalg.norm(q)
                        if 0.8 <= norm <= 1.2:
                            orientation = q / norm
                position_m = vector(arm.get(context["camera_joint"]), ("x", "y", "z"))
                if all(position_m.get(axis) is not None for axis in "xyz"):
                    initial_position_mm = np.asarray([position_m[axis] * 1000.0 for axis in "xyz"])
                    context["filters"] = {
                        "complementary": ComplementaryFilter(initial_position_mm, orientation),
                        "ekf": ExtendedKalmanFilter(initial_position_mm, orientation),
                    }
                    context["index"] = max(index + 1, 0)
                    context["last_imu_ns"] = camera_time

            if context["filters"]:
                while context["index"] < len(times) and times[context["index"]] <= camera_time:
                    sample_time = times[context["index"]]
                    sample = sensor_rows[context["index"]]
                    context["index"] += 1
                    dt = (sample_time - context["last_imu_ns"]) * 1e-9
                    context["last_imu_ns"] = sample_time
                    if dt <= 0 or dt > 0.1 or not as_bool(sample.get("valid")):
                        continue
                    acceleration_g = vector(sample.get("accel"), ("x", "y", "z"))
                    gyro_dps = vector(sample.get("gyro"), ("x", "y", "z"))
                    if not all(
                        acceleration_g.get(axis) is not None and gyro_dps.get(axis) is not None
                        for axis in "xyz"
                    ):
                        continue
                    accel_m_s2 = np.asarray([acceleration_g[axis] * 9.80665 for axis in "xyz"])
                    gyro_rad_s = np.deg2rad(np.asarray([gyro_dps[axis] for axis in "xyz"]))
                    for algorithm in context["filters"].values():
                        algorithm.predict(gyro_rad_s, accel_m_s2, dt)
                    context["updates"] += 1

                position_m = vector(arm.get(context["camera_joint"]), ("x", "y", "z"))
                if arm_valid and all(position_m.get(axis) is not None for axis in "xyz"):
                    vision_mm = np.asarray([position_m[axis] * 1000.0 for axis in "xyz"])
                    for algorithm in context["filters"].values():
                        algorithm.correct(vision_mm)

                for algorithm, estimator in context["filters"].items():
                    prefix = f"{algorithm}_sensor{sensor}"
                    if not np.isfinite(estimator.x).all():
                        raise ValueError(f"Non-finite {prefix} estimate at {camera_time}")
                    for field, values, axes in (
                        ("position_mm", estimator.x[:3], "xyz"),
                        ("velocity_mm_s", estimator.x[3:6], "xyz"),
                        ("orientation", estimator.x[6:10], "wxyz"),
                    ):
                        for axis, value in zip(axes, values, strict=True):
                            row[f"{prefix}_{field}_{axis}"] = float(value)
        output.append(row)

    if not any(context["updates"] for context in filter_context.values()):
        raise ValueError("No valid IMU updates overlapping the camera observations")
    output_path = destination / "fused_state.csv"
    with output_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(output)
    summary = {
        "camera_observations": len(output),
        "imu_updates": {str(k): v["updates"] for k, v in filter_context.items()},
        "filters_run": ["ComplementaryFilter", "ExtendedKalmanFilter"],
        "imu_sensor_mapping": {"0": "forearm/wrist", "1": "upper arm/elbow"},
        "unit_conversions": {
            "acceleration": "g to m/s^2",
            "gyro": "degrees/s to radians/s",
            "camera_position": "m to mm",
        },
        "coordinate_alignment_warning": "Preprocessing reports IMU-to-arm/camera alignment is uncalibrated; fused positions are exploratory and not validated for DMP training.",
        "output": output_path.name,
    }
    return summary
