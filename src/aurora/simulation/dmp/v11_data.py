# Christian, Majd
"""V11 archive eligibility, wrist preprocessing, kinematics and DMP fitting.

Processed camera and IMU rows establish eligibility and timing. Raw camera
positions drive the wrist model. Finger features are loaded in v11_train.
"""

from __future__ import annotations

import csv
import io
import json
import math
import re
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

from aurora.simulation.dmp.dmp import DMPModel, fit

from ..model.joint_limits import JOINT_LIMITS_RAD
from .dmp import rollout_stateful

SOURCE_COLUMNS = (
    "camera_elbow_angle_deg",
    "camera_shoulder_flexion_deg",
    "camera_shoulder_abduction_deg",
    "camera_shoulder_rotation_proxy_deg",
)
WRIST_COLUMNS = (
    "camera_wrist_x_m",
    "camera_wrist_y_m",
    "camera_wrist_z_m",
)

DEFAULT_SAMPLES = 201

ALPHA_CANONICAL = 4.0
ALPHA_TRANSFORMATION = 25.0
BETA_TRANSFORMATION = 6.25
MIN_CAMERA_SAMPLES = 20
MIN_IMU_SAMPLES = 20
_MOVEMENT_SUMMARY = re.compile(r"^processed/([^/]+)/([^/]+)/summary\.json$")


@dataclass
class Demonstration:
    participant: str
    session: str
    source_path: str
    duration_s: float
    trajectory_rad: np.ndarray
    camera_rows: int
    valid_camera_rows: int
    imu0_valid_rows: int
    imu1_valid_rows: int
    wrist_m: np.ndarray | None = None


@dataclass
class ManifestRow:
    participant: str
    session: str
    source_path: str
    accepted: bool
    reason: str
    split: str = "rejected"
    duration_s: float | None = None
    camera_rows: int = 0
    valid_camera_rows: int = 0
    imu0_valid_rows: int = 0
    imu1_valid_rows: int = 0


def _truth(value: object) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def _finite(value: object) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("non-finite value")
    return result


def _csv_rows(entry: zipfile.ZipInfo, archive: zipfile.ZipFile) -> list[dict[str, str]]:
    with (
        archive.open(entry, "r") as raw,
        io.TextIOWrapper(raw, encoding="utf-8-sig", newline="") as stream,
    ):
        return list(csv.DictReader(stream))


def _valid_imu_window(
    entry: zipfile.ZipInfo, archive: zipfile.ZipFile
) -> tuple[int, int | None, int | None]:
    count = 0
    timestamps: list[int] = []
    for row in _csv_rows(entry, archive):
        if not (_truth(row.get("valid")) and _truth(row.get("orientation_valid"))):
            continue
        try:
            quaternion = np.asarray(json.loads(row["orientation_quat"]), dtype=float)
            timestamp = int(row["timestamp_ns"])
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            continue
        if quaternion.shape == (4,) and np.all(np.isfinite(quaternion)):
            norm = float(np.linalg.norm(quaternion))
            if 0.8 <= norm <= 1.2:
                count += 1
                timestamps.append(timestamp)
    return (
        count,
        (min(timestamps) if timestamps else None),
        (max(timestamps) if timestamps else None),
    )


def _load_recording(
    archive: zipfile.ZipFile,
    entries: dict[str, zipfile.ZipInfo],
    participant: str,
    session: str,
    *,
    sample_count: int,
) -> tuple[Demonstration | None, ManifestRow]:
    prefix = f"processed/{participant}/{session}/"
    source_path = prefix + "fused_state.csv"
    row = ManifestRow(participant, session, source_path, False, "")
    required = {
        "fused": source_path,
        "imu0": prefix + "imu_sensor_0_processed.csv",
        "imu1": prefix + "imu_sensor_1_processed.csv",
    }
    missing = [name for name, path in required.items() if path not in entries]
    if missing:
        row.reason = "missing required processed file(s): " + ", ".join(missing)
        return None, row

    try:
        fused_rows = _csv_rows(entries[required["fused"]], archive)
    except (OSError, UnicodeError, csv.Error) as error:
        row.reason = f"cannot read fused_state.csv: {error}"
        return None, row
    row.camera_rows = len(fused_rows)

    camera_samples: list[tuple[int, float, list[float], list[float] | None]] = []
    for item in fused_rows:
        if not _truth(item.get("camera_arm_valid")):
            continue
        try:
            timestamp = int(item["timestamp_ns"])
            time_s = _finite(item["time_s"])
            values = [_finite(item[name]) for name in SOURCE_COLUMNS]
        except (KeyError, TypeError, ValueError):
            continue
        if max(abs(value) for value in values) > 360.0:
            continue
        try:
            wrist = [_finite(item[name]) for name in WRIST_COLUMNS]
        except (KeyError, TypeError, ValueError):
            wrist = None
        camera_samples.append((timestamp, time_s, values, wrist))

    # Duplicate host timestamps contain no new temporal information.
    unique: dict[int, tuple[int, float, list[float], list[float] | None]] = {}
    for item in camera_samples:
        unique[item[0]] = item
    camera_samples = sorted(unique.values(), key=lambda item: item[0])
    row.valid_camera_rows = len(camera_samples)
    if row.valid_camera_rows < MIN_CAMERA_SAMPLES:
        row.reason = f"only {row.valid_camera_rows} valid four-channel camera samples"
        return None, row

    imu_windows = []
    for key in ("imu0", "imu1"):
        try:
            imu_windows.append(_valid_imu_window(entries[required[key]], archive))
        except (OSError, UnicodeError, csv.Error) as error:
            row.reason = f"cannot read {key}: {error}"
            return None, row
    row.imu0_valid_rows, imu0_start, imu0_stop = imu_windows[0]
    row.imu1_valid_rows, imu1_start, imu1_stop = imu_windows[1]
    if row.imu0_valid_rows < MIN_IMU_SAMPLES or row.imu1_valid_rows < MIN_IMU_SAMPLES:
        row.reason = (
            "insufficient valid IMU orientation samples: "
            f"sensor0={row.imu0_valid_rows}, sensor1={row.imu1_valid_rows}"
        )
        return None, row

    camera_start, camera_stop = camera_samples[0][0], camera_samples[-1][0]
    if any(value is None for value in (imu0_start, imu0_stop, imu1_start, imu1_stop)):
        row.reason = "IMU validity window is unavailable"
        return None, row
    overlap_start = max(camera_start, int(imu0_start), int(imu1_start))
    overlap_stop = min(camera_stop, int(imu0_stop), int(imu1_stop))
    if overlap_stop <= overlap_start:
        row.reason = "camera and the two IMU streams do not overlap in host time"
        return None, row

    times = np.asarray([item[1] for item in camera_samples], dtype=float)
    values_deg = np.asarray([item[2] for item in camera_samples], dtype=float)
    wrist_values = np.asarray(
        [item[3] if item[3] is not None else [np.nan] * 3 for item in camera_samples],
        dtype=float,
    )
    order = np.argsort(times, kind="stable")
    times, values_deg, wrist_values = times[order], values_deg[order], wrist_values[order]
    keep = np.r_[True, np.diff(times) > 0]
    times, values_deg, wrist_values = times[keep], values_deg[keep], wrist_values[keep]
    duration = float(times[-1] - times[0])
    row.duration_s = duration
    if len(times) < MIN_CAMERA_SAMPLES or not 1.0 <= duration <= 30.0:
        row.reason = (
            f"invalid usable camera duration/sample count: {duration:.3f}s, {len(times)} rows"
        )
        return None, row
    if float(np.max(np.ptp(values_deg, axis=0))) < 5.0:
        row.reason = "four-channel trajectory contains less than 5 degrees of movement"
        return None, row

    target_time = np.linspace(times[0], times[-1], sample_count)
    resampled_deg = np.column_stack(
        [np.interp(target_time, times, values_deg[:, column]) for column in range(4)]
    )
    wrist_m = None
    wrist_valid = np.all(np.isfinite(wrist_values), axis=1)
    if int(np.count_nonzero(wrist_valid)) >= MIN_CAMERA_SAMPLES:
        wrist_m = np.column_stack(
            [
                np.interp(target_time, times[wrist_valid], wrist_values[wrist_valid, column])
                for column in range(3)
            ]
        )
    trajectory = np.radians(resampled_deg)
    if not np.all(np.isfinite(trajectory)):
        row.reason = "resampling produced non-finite joint values"
        return None, row

    row.accepted = True
    row.reason = "accepted"
    demonstration = Demonstration(
        participant=participant,
        session=session,
        source_path=source_path,
        duration_s=duration,
        trajectory_rad=trajectory,
        camera_rows=row.camera_rows,
        valid_camera_rows=row.valid_camera_rows,
        imu0_valid_rows=row.imu0_valid_rows,
        imu1_valid_rows=row.imu1_valid_rows,
        wrist_m=wrist_m,
    )
    return demonstration, row


def inspect_processed_archive(
    archive_path: Path | str,
    *,
    sample_count: int = DEFAULT_SAMPLES,
) -> tuple[list[Demonstration], list[ManifestRow]]:
    """Inspect every movement folder and return eligible demonstrations plus a manifest."""
    path = Path(archive_path)
    if sample_count < 31:
        raise ValueError("sample_count must be at least 31")
    if not path.is_file():
        raise FileNotFoundError(f"Processed dataset archive not found: {path}")
    demonstrations: list[Demonstration] = []
    manifest: list[ManifestRow] = []
    with zipfile.ZipFile(path, "r") as archive:
        entries = {entry.filename: entry for entry in archive.infolist() if not entry.is_dir()}
        recordings = []
        for name in entries:
            match = _MOVEMENT_SUMMARY.match(name)
            if match and match.group(2).startswith("T"):
                recordings.append(match.groups())
        for participant, session in sorted(recordings):
            demo, row = _load_recording(
                archive,
                entries,
                participant,
                session,
                sample_count=sample_count,
            )
            manifest.append(row)
            if demo is not None:
                demonstrations.append(demo)
    return demonstrations, manifest


def participant_split(demonstrations: list[Demonstration], *, seed: int = 2026) -> dict[str, str]:
    """Create deterministic train/validation/test groups with no participant leakage."""
    participants = sorted({demo.participant for demo in demonstrations})
    if len(participants) < 3:
        raise ValueError("At least three participants are required for leakage-free splitting")
    generator = np.random.default_rng(seed)
    generator.shuffle(participants)
    test_count = max(1, int(round(len(participants) * 0.15)))
    validation_count = max(1, int(round(len(participants) * 0.15)))
    test = set(participants[:test_count])
    validation = set(participants[test_count : test_count + validation_count])
    return {
        participant: (
            "test"
            if participant in test
            else "validation"
            if participant in validation
            else "train"
        )
        for participant in participants
    }


def _fit_model(
    demos: list[np.ndarray],
    *,
    tau: float,
    basis: int,
    ridge: float,
    derivative_method: str = "gradient",
    spatial_scale_mode: str = "endpoint",
) -> DMPModel:
    return fit(
        demos,
        tau=tau,
        dt=tau / (len(demos[0]) - 1),
        n_basis_functions=basis,
        alpha_canonical=ALPHA_CANONICAL,
        alpha_transformation=ALPHA_TRANSFORMATION,
        beta_transformation=BETA_TRANSFORMATION,
        ridge_lambda=ridge,
        derivative_method=derivative_method,
        spatial_scale_mode=spatial_scale_mode,
    )


class _SceneKinematics:
    def __init__(self) -> None:
        import pybullet as p

        from aurora.simulation.interactive.arm_control import build_joint_index_map
        from aurora.simulation.interactive.settings import ARM_BASE_POSITION_M, ARM_BASE_YAW_DEG
        from aurora.simulation.model.robot_model import (
            LEFT_HAND_LINK,
            link_name_index,
            load_left_arm,
        )

        self.p = p
        self.connection = p.connect(p.DIRECT)
        orientation = p.getQuaternionFromEuler([0, 0, math.radians(ARM_BASE_YAW_DEG)])
        self.robot = load_left_arm(p, ARM_BASE_POSITION_M, orientation)
        self.joints = build_joint_index_map(self.robot, p)
        self.hand = link_name_index(self.robot, p)[LEFT_HAND_LINK]

    def close(self) -> None:
        if self.p.isConnected(self.connection):
            self.p.disconnect(self.connection)

    def actuator_positions(self, actuator: np.ndarray) -> np.ndarray:
        """Forward-kinematics positions for already mapped actuator angles."""
        from aurora.simulation.model.robot_model import JOINT_MAPPING

        result = np.empty((len(actuator), 3))
        logical = ("elbow_x", "shoulder_y", "shoulder_z", "shoulder_x")
        for row, sample in enumerate(actuator):
            for column, name in enumerate(logical):
                self.p.resetJointState(
                    self.robot,
                    self.joints[name],
                    float(sample[column] * JOINT_MAPPING[column][2]),
                )
            result[row] = self.p.getLinkState(self.robot, self.hand, computeForwardKinematics=True)[
                4
            ]
        return result


def fit_reference(reference: np.ndarray, tau: float, basis: int, ridge: float) -> DMPModel:
    return _fit_model(
        [reference],
        tau=tau,
        basis=basis,
        ridge=ridge,
        derivative_method="savgol",
        spatial_scale_mode="absolute",
    )


def rollout_reference(
    model: DMPModel, reference: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    return rollout_stateful(
        model,
        reference[0],
        reference[-1],
        model.tau,
        model.tau / (len(reference) - 1),
        integration_substeps=8,
    )


HOME = np.radians([49, 31, 26, -48])
GRID = np.arange(201)


def read_data(folder):
    demos, _ = inspect_processed_archive(folder / "processed.zip", sample_count=201)
    split = participant_split(demos, seed=2026)
    rows = []
    with zipfile.ZipFile(folder / "raw data.zip") as archive:
        for d in demos:
            path = f"outputs/recordings/{d.participant}/{d.session}/camera/pose.json"
            frames = json.loads(archive.read(path))["data"]
            samples = {
                f["time_s"]: f["keypoints_camera_m"]["left_wrist"]
                for f in frames
                if "left_wrist" in f.get("keypoints_camera_m", {})
            }
            t = sorted(samples)
            if len(t) < 10 or not np.isfinite([samples[k] for k in t]).all():
                raise ValueError(f"Invalid wrist samples in {path}")
            rows.append(
                np.column_stack(
                    [
                        np.interp(np.linspace(t[0], t[-1], 201), t, y)
                        for y in zip(*(samples[k] for k in t), strict=True)
                    ]
                )
            )
    return dict(
        xyz=np.array(rows),
        q=np.array([d.trajectory_rad for d in demos]),
        group=np.array([split[d.participant] for d in demos]),
        tau=np.array([d.duration_s for d in demos]),
        id=np.array([d.session for d in demos]),
    )


def relative(raw):
    # Assumed camera depth -> forward, decreasing camera X -> right, Y -> up.
    filtered = gaussian_filter1d(raw, 4, axis=1)
    return (filtered - filtered[:, :1])[:, :, [2, 0, 1]]


def landmarks(x):
    # Timing proxies only. Never impose a spatial displacement.
    right = -x[:, 1]
    end = 50 + np.argmax(right[50:145])
    start = min(end - 16, np.argmax(right[:end] > 0.2 * right[end]))
    start = max(15, start)
    high = start + 5 + np.argmax(x[start + 5 : end - 4, 2])
    low = end + 5 + np.argmin(x[end + 5 : min(end + 42, 181), 2])
    return np.array([0, start, high, end, low, 200])


def warp(x, src, dst):
    t = np.interp(GRID, dst, src)
    return np.column_stack([np.interp(t, GRID, col) for col in x.T])


def inverse(scene, xyz):
    # Continuous local IK with small regularization and an interior margin.
    origin = scene.actuator_positions([HOME])[0]
    q = [HOME]
    lo, hi = JOINT_LIMITS_RAD.T
    for target in origin + xyz[1:]:

        def residual(a, target=target):
            return np.r_[scene.actuator_positions([a])[0] - target, 0.025 * (a - q[-1])]

        q.append(
            least_squares(
                residual, q[-1], bounds=(lo + 0.012, hi - 0.012), diff_step=0.001, max_nfev=25
            ).x
        )
    smooth = gaussian_filter1d(np.array(q), 3, axis=0, mode="nearest")
    smooth[0] = HOME
    return smooth
