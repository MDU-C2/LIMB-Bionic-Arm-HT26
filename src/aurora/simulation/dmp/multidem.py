"""Train and evaluate a participant-split multi-demonstration DMP.

The input is the read-only ``processed.zip`` produced by AURORA preprocessing.
Only synchronized camera joint estimates and IMU validity/provenance are read;
EMG and hand/grip data are deliberately outside this pipeline.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
import re
import zipfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

from aurora.simulation.dmp.dmp import DMPModel, fit, rollout_simple
from aurora.simulation.dmp.mimic import MIMIC_JOINTS

CHANNELS = MIMIC_JOINTS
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
CANDIDATE_BASIS = (15, 30, 50, 100)
DEFAULT_SAMPLES = 201
DEFAULT_RIDGE = 1e-4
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
    with archive.open(entry, "r") as raw:
        with io.TextIOWrapper(raw, encoding="utf-8-sig", newline="") as stream:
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
    return count, (min(timestamps) if timestamps else None), (max(timestamps) if timestamps else None)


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
        row.reason = f"invalid usable camera duration/sample count: {duration:.3f}s, {len(times)} rows"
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


def participant_split(
    demonstrations: list[Demonstration], *, seed: int = 2026
) -> dict[str, str]:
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
            "test" if participant in test else "validation" if participant in validation else "train"
        )
        for participant in participants
    }


def select_medoid(trajectories: list[np.ndarray]) -> int:
    """Select an observed trajectory closest to the pointwise cohort centre."""
    if not trajectories:
        raise ValueError("At least one trajectory is required")
    values = np.stack(trajectories)
    scale = np.maximum(np.ptp(values, axis=(0, 1)), np.radians(5.0))
    centre = np.median(values, axis=0)
    scores = np.mean(((values - centre) / scale) ** 2, axis=(1, 2))
    return int(np.argmin(scores))


def _dtw_align(
    demo: np.ndarray,
    reference: np.ndarray,
    scale: np.ndarray,
    *,
    slope_constrained: bool = False,
) -> np.ndarray:
    """Warp one demonstration onto the reference phase using multichannel DTW."""
    n_reference, n_demo = len(reference), len(demo)
    width = max(abs(n_reference - n_demo), int(math.ceil(max(n_reference, n_demo) * 0.25)))
    cost = np.full((n_reference + 1, n_demo + 1), np.inf, dtype=float)
    cost[0, 0] = 0.0
    for i in range(1, n_reference + 1):
        start = max(1, i - width)
        stop = min(n_demo, i + width)
        for j in range(start, stop + 1):
            distance = float(np.sum(((reference[i - 1] - demo[j - 1]) / scale) ** 2))
            if slope_constrained:
                # Limit local time dilation to 2:1. Long horizontal/vertical
                # runs otherwise turn genuine movement into repeated samples.
                cost[i, j] = distance + min(
                    cost[i - 1, j - 1],
                    cost[i - 1, j - 2] if j >= 2 else np.inf,
                    cost[i - 2, j - 1] if i >= 2 else np.inf,
                )
            else:
                cost[i, j] = distance + min(
                    cost[i - 1, j], cost[i, j - 1], cost[i - 1, j - 1]
                )
    if not math.isfinite(float(cost[-1, -1])):
        raise ValueError("DTW could not construct a monotonic phase path")

    matches: list[list[int]] = [[] for _ in range(n_reference)]
    i, j = n_reference, n_demo
    while i > 0 and j > 0:
        matches[i - 1].append(j - 1)
        if slope_constrained:
            predecessor = int(
                np.argmin(
                    (
                        cost[i - 1, j - 1],
                        cost[i - 1, j - 2] if j >= 2 else np.inf,
                        cost[i - 2, j - 1] if i >= 2 else np.inf,
                    )
                )
            )
            if predecessor == 0:
                i, j = i - 1, j - 1
            elif predecessor == 1:
                i, j = i - 1, j - 2
            else:
                i, j = i - 2, j - 1
        else:
            predecessor = int(
                np.argmin((cost[i - 1, j], cost[i, j - 1], cost[i - 1, j - 1]))
            )
            if predecessor == 0:
                i -= 1
            elif predecessor == 1:
                j -= 1
            else:
                i -= 1
                j -= 1
    aligned = np.empty_like(reference)
    known = []
    for index, source_indices in enumerate(matches):
        if source_indices:
            aligned[index] = np.mean(demo[source_indices], axis=0)
            known.append(index)
    if len(known) < 2:
        raise ValueError("DTW phase path contains too few matched samples")
    missing = sorted(set(range(n_reference)) - set(known))
    for channel in range(reference.shape[1]):
        if missing:
            aligned[missing, channel] = np.interp(missing, known, aligned[known, channel])
    # Exact measured endpoints are retained for DMP start/goal adaptation.
    aligned[0], aligned[-1] = demo[0], demo[-1]
    return aligned


def align_to_reference(
    trajectories: Iterable[np.ndarray],
    reference: np.ndarray,
    scale: np.ndarray,
    *,
    slope_constrained: bool = False,
) -> list[np.ndarray]:
    return [
        _dtw_align(
            np.asarray(item, dtype=float),
            reference,
            scale,
            slope_constrained=slope_constrained,
        )
        for item in trajectories
    ]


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


def _rollout(model: DMPModel, target: np.ndarray) -> np.ndarray:
    return rollout_simple(
        model,
        target[0],
        target[-1],
        tau=model.tau,
        dt=model.tau / (len(target) - 1),
    )


def adapt_direct_playback(reference: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Adapt an observed direct-playback template to measured start and goal poses."""
    phase = np.linspace(0.0, 1.0, len(reference))[:, None]
    shifted = reference + target[0] - reference[0]
    endpoint_correction = target[-1] - shifted[-1]
    result = shifted + phase * endpoint_correction
    result[0], result[-1] = target[0], target[-1]
    return result


def _joint_rmse_deg(model: DMPModel, validation: list[np.ndarray]) -> tuple[float, list[float]]:
    errors = np.concatenate([_rollout(model, target) - target for target in validation], axis=0)
    per_channel = np.degrees(np.sqrt(np.mean(errors**2, axis=0)))
    return float(np.degrees(np.sqrt(np.mean(errors**2)))), per_channel.tolist()


def _jerk_rms(trajectory: np.ndarray, duration_s: float) -> float:
    dt = duration_s / (len(trajectory) - 1)
    velocity = np.gradient(trajectory, dt, axis=0)
    acceleration = np.gradient(velocity, dt, axis=0)
    jerk = np.gradient(acceleration, dt, axis=0)
    return float(np.sqrt(np.mean(jerk**2)))


def retargeted_actuator_trajectory(trajectory: np.ndarray) -> np.ndarray:
    """Map anatomical radians to actuator radians with the existing start-pose offset."""
    from aurora.sensors.fusion import anatomical_reference_angles, retarget_reference
    from aurora.simulation.dmp.experiment import actuator_angles
    from aurora.simulation.interactive.settings import LIVE_ALIGNMENT_POSE_DEG

    human = np.degrees(np.asarray(trajectory, dtype=float))
    human_reference = dict(zip(CHANNELS, human[0], strict=True))
    robot_reference = anatomical_reference_angles(LIVE_ALIGNMENT_POSE_DEG)
    retargeted = np.asarray(
        [
            [
                retarget_reference(
                    dict(zip(CHANNELS, sample, strict=True)),
                    human_reference,
                    robot_reference,
                )[name]
                for name in CHANNELS
            ]
            for sample in human
        ],
        dtype=float,
    )
    return actuator_angles(
        np.radians(retargeted), "human_estimates_with_rotation_proxy"
    )


def _robot_limit_clip_fraction(trajectory: np.ndarray) -> float:
    from aurora.simulation.model.joint_limits import clamp_dmp_vector

    requested = retargeted_actuator_trajectory(trajectory)
    return float(np.count_nonzero(requested != clamp_dmp_vector(requested)) / requested.size)


class _PyBulletKinematics:
    def __init__(self) -> None:
        import pybullet as p

        from aurora.simulation.interactive.arm_control import build_joint_index_map
        from aurora.simulation.model.robot_model import LEFT_HAND_LINK, link_name_index, load_left_arm

        self.p = p
        self.connection = p.connect(p.DIRECT)
        if self.connection < 0:
            raise RuntimeError("Could not connect to PyBullet for end-effector evaluation")
        self.robot = load_left_arm(p, base_position=(0.0, 0.0, 0.0))
        self.joints = build_joint_index_map(self.robot, p)
        self.hand_link = link_name_index(self.robot, p)[LEFT_HAND_LINK]

    def close(self) -> None:
        if self.p.isConnected(self.connection):
            self.p.disconnect(self.connection)

    def positions(self, trajectory: np.ndarray) -> np.ndarray:
        from aurora.simulation.model.joint_limits import clamp_dmp_vector
        from aurora.simulation.model.robot_model import JOINT_MAPPING

        actuator = clamp_dmp_vector(retargeted_actuator_trajectory(trajectory))
        output = np.empty((len(trajectory), 3), dtype=float)
        for row_index, sample in enumerate(actuator):
            for column, (_, urdf_name, sign) in enumerate(JOINT_MAPPING):
                logical_name = {
                    "jLeftElbow_roty": "elbow_x",
                    "jLeftShoulder_roty": "shoulder_y",
                    "jLeftShoulder_rotz": "shoulder_z",
                    "jLeftShoulder_rotx": "shoulder_x",
                }[urdf_name]
                self.p.resetJointState(
                    self.robot, self.joints[logical_name], float(sample[column] * sign)
                )
            output[row_index] = self.p.getLinkState(
                self.robot, self.hand_link, computeForwardKinematics=True
            )[4]
        return output


def _evaluate_methods(
    test_demos: list[Demonstration],
    aligned_test: list[np.ndarray],
    *,
    direct_reference: np.ndarray,
    single_model: DMPModel,
    multi_model: DMPModel,
) -> tuple[dict[str, dict[str, object]], dict[str, np.ndarray]]:
    predictors = {
        "direct_playback": lambda target: adapt_direct_playback(direct_reference, target),
        "single_demo_dmp": lambda target: _rollout(single_model, target),
        "multi_demo_dmp": lambda target: _rollout(multi_model, target),
    }
    accumulated: dict[str, dict[str, object]] = {}
    representative: dict[str, np.ndarray] = {"reference": aligned_test[0]}
    kinematics = _PyBulletKinematics()
    try:
        reference_positions = [kinematics.positions(target) for target in aligned_test]
        for method, predictor in predictors.items():
            all_errors = []
            ee_squared = 0.0
            ee_count = 0
            endpoint_errors = []
            predicted_smoothness = []
            reference_smoothness = []
            clip_fractions = []
            predictions = []
            for index, (demo, target) in enumerate(zip(test_demos, aligned_test, strict=True)):
                predicted = predictor(target)
                predictions.append(predicted)
                all_errors.append(predicted - target)
                predicted_positions = kinematics.positions(predicted)
                delta = predicted_positions - reference_positions[index]
                ee_squared += float(np.sum(delta**2))
                ee_count += int(delta.size / 3)
                endpoint_errors.append(float(np.linalg.norm(delta[-1])))
                predicted_smoothness.append(_jerk_rms(predicted, demo.duration_s))
                reference_smoothness.append(_jerk_rms(target, demo.duration_s))
                clip_fractions.append(_robot_limit_clip_fraction(predicted))
            errors = np.concatenate(all_errors, axis=0)
            rmse_channel = np.degrees(np.sqrt(np.mean(errors**2, axis=0)))
            accumulated[method] = {
                "joint_rmse_deg": float(np.degrees(np.sqrt(np.mean(errors**2)))),
                "joint_rmse_by_channel_deg": dict(zip(CHANNELS, rmse_channel.tolist(), strict=True)),
                "maximum_joint_error_deg": float(np.degrees(np.max(np.abs(errors)))),
                "end_effector_trajectory_rmse_m": float(math.sqrt(ee_squared / ee_count)),
                "endpoint_error_mean_m": float(np.mean(endpoint_errors)),
                "endpoint_error_max_m": float(np.max(endpoint_errors)),
                "jerk_rms_rad_s3": float(np.mean(predicted_smoothness)),
                "reference_jerk_rms_rad_s3": float(np.mean(reference_smoothness)),
                "robot_limit_clipped_fraction": float(np.mean(clip_fractions)),
                "evaluated_recordings": len(test_demos),
            }
            representative[method] = predictions[0]
    finally:
        kinematics.close()
    return accumulated, representative


def _archive_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(8 * 1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def _write_manifest(path: Path, manifest: list[ManifestRow]) -> None:
    fields = list(asdict(manifest[0])) if manifest else list(ManifestRow.__dataclass_fields__)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(asdict(row) for row in manifest)


def _save_plots(
    output: Path,
    basis_results: list[dict[str, object]],
    comparisons: dict[str, dict[str, object]],
    representative: dict[str, np.ndarray],
    tau: float,
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    basis = [int(item["basis_functions"]) for item in basis_results]
    score = [float(item["validation_joint_rmse_deg"]) for item in basis_results]
    figure, axis = plt.subplots(figsize=(7, 4))
    axis.plot(basis, score, marker="o")
    axis.set(xlabel="Gaussian basis functions", ylabel="Validation joint RMSE (deg)")
    axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(output / "basis_validation.png", dpi=150)
    plt.close(figure)

    methods = list(comparisons)
    labels = [name.replace("_", " ") for name in methods]
    figure, axes = plt.subplots(1, 3, figsize=(13, 4))
    for axis, key, label in (
        (axes[0], "joint_rmse_deg", "Joint RMSE (deg)"),
        (axes[1], "end_effector_trajectory_rmse_m", "End-effector RMSE (m)"),
        (axes[2], "endpoint_error_mean_m", "Endpoint error (m)"),
    ):
        axis.bar(labels, [float(comparisons[name][key]) for name in methods])
        axis.set_ylabel(label)
        axis.tick_params(axis="x", rotation=20)
        axis.grid(axis="y", alpha=0.3)
    figure.tight_layout()
    figure.savefig(output / "method_comparison.png", dpi=150)
    plt.close(figure)

    time_s = np.linspace(0.0, tau, len(representative["reference"]))
    figure, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for channel, axis in enumerate(axes):
        for name, trajectory in representative.items():
            axis.plot(time_s, np.degrees(trajectory[:, channel]), label=name.replace("_", " "))
        axis.set_ylabel(f"{CHANNELS[channel]} (deg)")
        axis.grid(alpha=0.25)
    axes[0].legend(ncol=2)
    axes[-1].set_xlabel("Aligned movement time (s)")
    figure.tight_layout()
    figure.savefig(output / "representative_trajectories.png", dpi=150)
    plt.close(figure)


def train_and_evaluate(
    archive_path: Path | str,
    output_directory: Path | str,
    *,
    sample_count: int = DEFAULT_SAMPLES,
    seed: int = 2026,
    ridge_lambda: float = DEFAULT_RIDGE,
) -> dict[str, object]:
    """Run the complete real-data experiment and save the trained deployment model."""
    archive_path = Path(archive_path).resolve()
    output = Path(output_directory).resolve()
    output.mkdir(parents=True, exist_ok=True)
    demos, manifest = inspect_processed_archive(archive_path, sample_count=sample_count)
    if not demos:
        raise ValueError("No eligible demonstrations were found")
    split_by_participant = participant_split(demos, seed=seed)
    manifest_by_key = {(row.participant, row.session): row for row in manifest}
    for demo in demos:
        split = split_by_participant[demo.participant]
        manifest_by_key[(demo.participant, demo.session)].split = split

    split_demos = {
        name: [demo for demo in demos if split_by_participant[demo.participant] == name]
        for name in ("train", "validation", "test")
    }
    if any(not values for values in split_demos.values()):
        raise ValueError("Participant split produced an empty train, validation, or test set")

    train_values = [demo.trajectory_rad for demo in split_demos["train"]]
    medoid_index = select_medoid(train_values)
    train_reference = train_values[medoid_index]
    scale = np.maximum(np.ptp(np.stack(train_values), axis=(0, 1)), np.radians(5.0))
    aligned = {
        name: align_to_reference(
            [demo.trajectory_rad for demo in values], train_reference, scale
        )
        for name, values in split_demos.items()
    }
    tau = float(np.median([demo.duration_s for demo in split_demos["train"]]))
    basis_results = []
    candidate_models: dict[int, DMPModel] = {}
    for basis in CANDIDATE_BASIS:
        model = _fit_model(aligned["train"], tau=tau, basis=basis, ridge=ridge_lambda)
        score, per_channel = _joint_rmse_deg(model, aligned["validation"])
        candidate_models[basis] = model
        basis_results.append(
            {
                "basis_functions": basis,
                "validation_joint_rmse_deg": score,
                "validation_joint_rmse_by_channel_deg": dict(
                    zip(CHANNELS, per_channel, strict=True)
                ),
            }
        )
    selected_basis = min(
        CANDIDATE_BASIS,
        key=lambda basis: (
            next(
                float(item["validation_joint_rmse_deg"])
                for item in basis_results
                if item["basis_functions"] == basis
            ),
            basis,
        ),
    )
    evaluation_multi = candidate_models[selected_basis]
    evaluation_single = _fit_model(
        [train_reference], tau=tau, basis=selected_basis, ridge=ridge_lambda
    )
    comparisons, representative = _evaluate_methods(
        split_demos["test"],
        aligned["test"],
        direct_reference=train_reference,
        single_model=evaluation_single,
        multi_model=evaluation_multi,
    )

    # Refit the deployable model after held-out evaluation so every eligible
    # recording contributes to the final weights.
    all_values = [demo.trajectory_rad for demo in demos]
    final_medoid_index = select_medoid(all_values)
    final_reference = all_values[final_medoid_index]
    final_scale = np.maximum(np.ptp(np.stack(all_values), axis=(0, 1)), np.radians(5.0))
    final_aligned = align_to_reference(all_values, final_reference, final_scale)
    final_tau = float(np.median([demo.duration_s for demo in demos]))
    final_multi = _fit_model(
        final_aligned, tau=final_tau, basis=selected_basis, ridge=ridge_lambda
    )
    final_single = _fit_model(
        [final_reference], tau=final_tau, basis=selected_basis, ridge=ridge_lambda
    )
    default_start = np.median(np.stack([item[0] for item in final_aligned]), axis=0)
    default_goal = np.median(np.stack([item[-1] for item in final_aligned]), axis=0)

    np.savez_compressed(
        output / "model.npz",
        multi_weights=final_multi.weights,
        single_weights=final_single.weights,
        centers=final_multi.centers,
        widths=final_multi.widths,
        direct_reference_rad=final_reference,
        default_start_rad=default_start,
        default_goal_rad=default_goal,
        channels=np.asarray(CHANNELS),
        tau=np.asarray(final_tau),
        alpha_canonical=np.asarray(final_multi.alpha_canonical),
        alpha_transformation=np.asarray(final_multi.alpha_transformation),
        beta_transformation=np.asarray(final_multi.beta_transformation),
        selected_basis=np.asarray(selected_basis),
        sample_count=np.asarray(sample_count),
    )
    _write_manifest(output / "dataset_manifest.csv", manifest)
    archive_hash = _archive_sha256(archive_path)
    split_summary = {
        name: {
            "participants": sorted({demo.participant for demo in values}),
            "recordings": len(values),
        }
        for name, values in split_demos.items()
    }
    results: dict[str, object] = {
        "status": "complete",
        "dataset": {
            "archive": str(archive_path),
            "archive_sha256": archive_hash,
            "original_modified": False,
            "movement_recordings_inspected": len(manifest),
            "accepted_recordings": len(demos),
            "rejected_recordings": len(manifest) - len(demos),
            "participants_accepted": len({demo.participant for demo in demos}),
            "channels": list(CHANNELS),
            "source_columns": list(SOURCE_COLUMNS),
            "emg_used": False,
            "grip_used": False,
        },
        "split": split_summary,
        "alignment": {
            "method": "four-channel monotonic dynamic time warping to an observed training medoid",
            "resampled_samples": sample_count,
            "manual_selection": False,
        },
        "training": {
            "candidate_basis_functions": list(CANDIDATE_BASIS),
            "selected_basis_functions": selected_basis,
            "ridge_lambda": ridge_lambda,
            "derivative_method": "gradient",
            "alpha_canonical": ALPHA_CANONICAL,
            "alpha_transformation": ALPHA_TRANSFORMATION,
            "beta_transformation": BETA_TRANSFORMATION,
            "validation_results": basis_results,
            "final_refit_recordings": len(final_aligned),
        },
        "test_comparison": comparisons,
        "mapping": {
            "input_units": "degrees in processed CSV; converted once to radians",
            "channel_order": list(CHANNELS),
            "robot_mapping": {
                "elbow_x": "+elbow_flexion",
                "shoulder_y": "90 degrees - shoulder_flexion",
                "shoulder_z": "-shoulder_abduction",
                "shoulder_x": "-shoulder_rotation_proxy",
            },
            "offset": "each trajectory start is retargeted to existing LIVE_ALIGNMENT_POSE_DEG",
            "limits": "existing LEFT_ARM_LIMITS_DEG clamps are applied in simulation",
        },
        "saved_model": str(output / "model.npz"),
        "limitations": [
            "Processed metadata states that physical sensor alignment/timing accuracy was not validated.",
            "IMU sensor-to-arm frames are uncalibrated, so IMU quaternions are validated for overlap/provenance but are not re-fused into joint angles.",
            "Camera shoulder rotation is an anatomical proxy rather than a directly measured actuator angle.",
            "Test metrics are simulation/kinematic reconstruction metrics, not physical robot tracking accuracy.",
        ],
    }
    (output / "results.json").write_text(
        json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    config = {
        "format_version": 1,
        "model_file": "model.npz",
        "results_file": "results.json",
        "manifest_file": "dataset_manifest.csv",
        "channels": list(CHANNELS),
        "selected_basis_functions": selected_basis,
        "sample_count": sample_count,
        "tau_s": final_tau,
        "ridge_lambda": ridge_lambda,
        "derivative_method": "gradient",
        "deployment_training": "all eligible demonstrations after held-out evaluation",
        "available_playback_models": ["direct", "single", "multi"],
    }
    (output / "config.json").write_text(
        json.dumps(config, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    _save_plots(output, basis_results, comparisons, representative, tau)
    return results


def load_saved_model_trajectory(
    model_path: Path | str, *, method: str = "multi"
) -> tuple[np.ndarray, float]:
    """Load a deployment artifact and create its default human-space trajectory."""
    if method not in {"direct", "single", "multi"}:
        raise ValueError("method must be direct, single, or multi")
    path = Path(model_path)
    with np.load(path, allow_pickle=False) as data:
        direct = np.asarray(data["direct_reference_rad"], dtype=float)
        start = np.asarray(data["default_start_rad"], dtype=float)
        goal = np.asarray(data["default_goal_rad"], dtype=float)
        tau = float(data["tau"])
        sample_count = int(data["sample_count"])
        if tuple(data["channels"].tolist()) != CHANNELS:
            raise ValueError("Saved model channel order does not match the AURORA DMP contract")
        target = np.linspace(start, goal, sample_count)
        if method == "direct":
            return adapt_direct_playback(direct, target), tau / (sample_count - 1)
        weights = np.asarray(data[f"{method}_weights"], dtype=float)
        model = DMPModel(
            weights=weights,
            centers=np.asarray(data["centers"], dtype=float),
            widths=np.asarray(data["widths"], dtype=float),
            alpha_canonical=float(data["alpha_canonical"]),
            alpha_transformation=float(data["alpha_transformation"]),
            beta_transformation=float(data["beta_transformation"]),
            tau=tau,
            n_joints=4,
        )
        trajectory = rollout_simple(model, start, goal, tau=tau, dt=tau / (sample_count - 1))
        return trajectory, tau / (sample_count - 1)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=Path(r"D:\processed.zip"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/dmp_multidem"))
    parser.add_argument("--samples", type=int, default=DEFAULT_SAMPLES)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--ridge", type=float, default=DEFAULT_RIDGE)
    args = parser.parse_args(argv)
    try:
        results = train_and_evaluate(
            args.dataset,
            args.output,
            sample_count=args.samples,
            seed=args.seed,
            ridge_lambda=args.ridge,
        )
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as error:
        print(f"Multi-demonstration DMP failed: {error}", flush=True)
        return 1
    print(
        "Training complete: "
        f"{results['dataset']['accepted_recordings']} accepted recordings; "
        f"model={results['saved_model']}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
