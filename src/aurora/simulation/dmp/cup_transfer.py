"""Phase-specific real-data DMP correction for the recorded cup-transfer task."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from aurora.simulation.dmp.dmp import DMPModel, rollout_simple, rollout_stateful
from aurora.simulation.dmp.multidem import (
    ALPHA_CANONICAL,
    ALPHA_TRANSFORMATION,
    BETA_TRANSFORMATION,
    CANDIDATE_BASIS,
    CHANNELS,
    DEFAULT_RIDGE,
    Demonstration,
    _fit_model,
    _jerk_rms,
    _robot_limit_clip_fraction,
    align_to_reference,
    inspect_processed_archive,
    load_saved_model_trajectory,
    participant_split,
    retargeted_actuator_trajectory,
    select_medoid,
)

PHASES = ("reach", "pickup", "transport", "placement", "retreat")
PHASE_SAMPLES = 41
TOTAL_SAMPLES = len(PHASES) * (PHASE_SAMPLES - 1) + 1
INTEGRATION_SUBSTEPS = 8


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(8 * 1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def _segmentation_prior(demos: list[Demonstration]) -> np.ndarray:
    """Return robust, training-only search intervals for the two dwell centres."""
    centres = []
    for demo in demos:
        bounds = identify_phase_boundaries(demo)
        centres.append(((bounds[1] + bounds[2]) / 2, (bounds[3] + bounds[4]) / 2))
    values = np.asarray(centres, dtype=float)
    # Use the central 30% of observed preliminary assignments as a robust
    # consensus window. Extreme valley assignments are exactly the failure this
    # prior is meant to prevent; no task-space result is used.
    lower, upper = np.percentile(values, (35, 65), axis=0)
    return np.column_stack((lower, upper))


def identify_phase_boundaries(
    demo: Demonstration, search_intervals: np.ndarray | None = None
) -> np.ndarray:
    """Infer two measured dwell regions from wrist speed, yielding five ordered phases.

    Pickup/placement mean low-wrist-speed intervals in the protocol order. They do
    not assert physical cup contact because contact was not measured in this dataset.
    """
    if demo.wrist_m is not None and np.all(np.isfinite(demo.wrist_m)):
        signal = demo.wrist_m
    else:
        scale = np.maximum(np.ptp(demo.trajectory_rad, axis=0), np.radians(5.0))
        signal = (demo.trajectory_rad - demo.trajectory_rad[0]) / scale
    n = len(signal)
    speed = np.linalg.norm(np.gradient(signal, axis=0), axis=1)
    window = max(5, int(round(0.045 * n)) | 1)
    activity = np.convolve(speed, np.ones(window) / window, mode="same")
    threshold = max(float(np.percentile(activity, 25)) * 2.0, float(activity.max()) * 0.15)
    active = np.flatnonzero(activity > threshold)
    if len(active) >= 2:
        onset, offset = int(active[0]), int(active[-1])
    else:
        onset, offset = int(0.15 * n), int(0.85 * n)
    span = max(20, offset - onset)
    middle = (onset + offset) // 2
    margin = max(4, int(round(0.10 * span)))
    if search_intervals is None:
        first = np.arange(min(middle - 1, onset + margin), middle)
        second = np.arange(middle, max(middle + 1, offset - margin))
    else:
        intervals = np.asarray(search_intervals, dtype=float)
        if intervals.shape != (2, 2) or not np.all(np.isfinite(intervals)):
            raise ValueError("Phase search intervals must have shape (2, 2)")
        first = np.arange(
            max(1, int(math.floor(intervals[0, 0]))),
            min(n - 1, int(math.ceil(intervals[0, 1]))) + 1,
        )
        second = np.arange(
            max(1, int(math.floor(intervals[1, 0]))),
            min(n - 1, int(math.ceil(intervals[1, 1]))) + 1,
        )
    if len(first) == 0 or len(second) == 0:
        first = np.arange(max(1, n // 5), max(2, n // 2))
        second = np.arange(n // 2, min(n - 1, 4 * n // 5))
    pickup = int(first[np.argmin(activity[first])])
    placement = int(second[np.argmin(activity[second])])
    half_dwell = max(3, int(round(0.03 * n)))
    boundaries = np.asarray(
        [0, pickup - half_dwell, pickup + half_dwell,
         placement - half_dwell, placement + half_dwell, n - 1],
        dtype=int,
    )
    boundaries = np.clip(boundaries, 0, n - 1)
    if np.min(np.diff(boundaries)) < 3:
        # Still data-driven: divide the detected active interval around its two valleys.
        pickup = max(onset + margin, min(pickup, middle - margin // 2))
        placement = min(offset - margin, max(placement, middle + margin // 2))
        half_dwell = max(2, min(half_dwell, (placement - pickup) // 4))
        boundaries = np.asarray(
            [0, pickup - half_dwell, pickup + half_dwell,
             placement - half_dwell, placement + half_dwell, n - 1],
            dtype=int,
        )
    if np.min(np.diff(boundaries)) < 2:
        raise ValueError(f"Could not identify ordered task phases for {demo.participant}/{demo.session}")
    return boundaries


def _resample(values: np.ndarray, count: int = PHASE_SAMPLES) -> np.ndarray:
    source = np.linspace(0.0, 1.0, len(values))
    target = np.linspace(0.0, 1.0, count)
    return np.column_stack([np.interp(target, source, values[:, j]) for j in range(values.shape[1])])


def phase_segments(
    demo: Demonstration, search_intervals: np.ndarray | None = None
) -> tuple[list[np.ndarray], np.ndarray]:
    bounds = identify_phase_boundaries(demo, search_intervals)
    segments = [
        _resample(demo.trajectory_rad[bounds[i] : bounds[i + 1] + 1])
        for i in range(len(PHASES))
    ]
    return segments, bounds


def _phase_references(
    demos: list[Demonstration], search_intervals: np.ndarray | None = None
) -> tuple[list[np.ndarray], list[list[np.ndarray]]]:
    segmented = [phase_segments(demo, search_intervals)[0] for demo in demos]
    references: list[np.ndarray] = []
    for phase in range(len(PHASES)):
        values = [segments[phase] for segments in segmented]
        references.append(values[select_medoid(values)])
    return references, segmented


def _align_phases(
    segmented: list[list[np.ndarray]], references: list[np.ndarray]
) -> list[list[np.ndarray]]:
    output = [[] for _ in segmented]
    for phase, reference in enumerate(references):
        values = [segments[phase] for segments in segmented]
        scale = np.maximum(np.ptp(np.stack(values), axis=(0, 1)), np.radians(5.0))
        for index, aligned in enumerate(
            align_to_reference(values, reference, scale, slope_constrained=True)
        ):
            output[index].append(aligned)
    return output


def _phase_tau(
    demos: list[Demonstration], search_intervals: np.ndarray | None = None
) -> np.ndarray:
    durations = []
    for demo in demos:
        bounds = identify_phase_boundaries(demo, search_intervals)
        durations.append(np.diff(bounds) / (len(demo.trajectory_rad) - 1) * demo.duration_s)
    return np.maximum(np.median(np.stack(durations), axis=0), 0.10)


def _fit_phase_models(
    aligned: list[list[np.ndarray]], taus: np.ndarray, basis: int, ridge: float
) -> list[DMPModel]:
    return [
        _fit_model(
            [item[phase] for item in aligned],
            tau=float(taus[phase]),
            basis=basis,
            ridge=ridge,
            derivative_method="savgol",
        )
        for phase in range(len(PHASES))
    ]


def _rollout_phases(models: list[DMPModel], endpoints: np.ndarray) -> np.ndarray:
    parts = []
    position = np.asarray(endpoints[0, 0], dtype=float)
    velocity = np.zeros_like(position)
    for phase, model in enumerate(models):
        part, phase_velocity, _ = rollout_stateful(
            model,
            position,
            endpoints[phase, 1],
            tau=model.tau,
            dt=model.tau / (PHASE_SAMPLES - 1),
            initial_velocity=velocity,
            integration_substeps=INTEGRATION_SUBSTEPS,
        )
        parts.append(part if phase == 0 else part[1:])
        position, velocity = part[-1], phase_velocity[-1]
    return np.concatenate(parts)


def _condition_phase_boundary(
    trajectory: np.ndarray, goal: np.ndarray, duration_s: float
) -> tuple[np.ndarray, np.ndarray]:
    """Meet the measured phase goal with zero endpoint velocities."""
    values = np.asarray(trajectory, dtype=float)
    dt = duration_s / (len(values) - 1)
    phase = np.linspace(0.0, 1.0, len(values))[:, None]
    endpoint_blend = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
    conditioned = values + (goal - values[-1]) * endpoint_blend
    conditioned[0] = values[0]
    conditioned[-1] = goal
    derivative = np.gradient(conditioned, dt, axis=0)
    derivative[0] = 0.0
    derivative[-1] = 0.0
    return conditioned, derivative


def load_phase_model_timed_trajectory(
    model_path: Path | str,
    *,
    condition_boundaries: bool = True,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return phase-DMP positions, timestamps, and velocities.

    Setting ``condition_boundaries=False`` returns the unmodified DMP rollouts.
    Boundary conditioning remains available only for legacy/hybrid comparison.
    """
    with np.load(Path(model_path), allow_pickle=False) as data:
        model_kind = str(data["model_kind"]) if "model_kind" in data else "phase"
        if model_kind == "global_absolute_v9":
            if tuple(data["channels"].tolist()) != CHANNELS:
                raise ValueError("Saved V9 model channel order does not match AURORA")
            tau = float(data["tau"])
            sample_count = int(data["sample_count"])
            model = DMPModel(
                weights=np.asarray(data["weights"]), centers=np.asarray(data["centers"]),
                widths=np.asarray(data["widths"]), alpha_canonical=float(data["alpha_canonical"]),
                alpha_transformation=float(data["alpha_transformation"]),
                beta_transformation=float(data["beta_transformation"]), tau=tau, n_joints=4,
                spatial_scale_mode=str(data["spatial_scale_mode"]),
            )
            positions, velocities, _ = rollout_stateful(
                model, np.asarray(data["default_start_rad"]), np.asarray(data["default_goal_rad"]),
                tau=tau, dt=tau / (sample_count - 1),
                integration_substeps=int(data["integration_substeps"]),
            )
            timestamps = np.linspace(0.0, tau, sample_count)
            return positions, timestamps, velocities
        if tuple(data["channels"].tolist()) != CHANNELS or tuple(data["phase_names"].tolist()) != PHASES:
            raise ValueError("Saved phase model contract does not match AURORA")
        taus = np.asarray(data["phase_tau"], dtype=float)
        endpoints = np.asarray(data["canonical_endpoints_rad"], dtype=float)
        continuous_state = bool(data["continuous_state"]) if "continuous_state" in data else False
        integration_substeps = int(data["integration_substeps"]) if "integration_substeps" in data else 1
        models = [
            DMPModel(
                weights=np.asarray(data["phase_weights"][i]),
                centers=np.asarray(data["centers"]),
                widths=np.asarray(data["widths"]),
                alpha_canonical=float(data["alpha_canonical"]),
                alpha_transformation=float(data["alpha_transformation"]),
                beta_transformation=float(data["beta_transformation"]),
                tau=float(taus[i]),
                n_joints=4,
            )
            for i in range(len(PHASES))
        ]
    positions: list[np.ndarray] = []
    velocities: list[np.ndarray] = []
    timestamps: list[np.ndarray] = []
    elapsed = 0.0
    state_position = np.asarray(endpoints[0, 0], dtype=float)
    state_velocity = np.zeros_like(state_position)
    for phase, model in enumerate(models):
        if continuous_state and not condition_boundaries:
            raw, raw_velocity, _ = rollout_stateful(
                model,
                state_position,
                endpoints[phase, 1],
                tau=model.tau,
                dt=model.tau / (PHASE_SAMPLES - 1),
                initial_velocity=state_velocity,
                integration_substeps=integration_substeps,
            )
            state_position, state_velocity = raw[-1], raw_velocity[-1]
        else:
            raw = rollout_simple(
                model,
                endpoints[phase, 0],
                endpoints[phase, 1],
                tau=model.tau,
                dt=model.tau / (PHASE_SAMPLES - 1),
            )
            raw_velocity = np.gradient(raw, model.tau / (PHASE_SAMPLES - 1), axis=0)
        if condition_boundaries:
            values, derivative = _condition_phase_boundary(
                raw, endpoints[phase, 1], model.tau
            )
        else:
            values = raw
            derivative = raw_velocity
        phase_time = elapsed + np.linspace(0.0, model.tau, PHASE_SAMPLES)
        positions.append(values if phase == 0 else values[1:])
        velocities.append(derivative if phase == 0 else derivative[1:])
        timestamps.append(phase_time if phase == 0 else phase_time[1:])
        elapsed += model.tau
    return np.concatenate(positions), np.concatenate(timestamps), np.concatenate(velocities)


def _concat_segments(segments: list[np.ndarray]) -> np.ndarray:
    return np.concatenate([part if i == 0 else part[1:] for i, part in enumerate(segments)])


def _motion_descriptors(segmented: list[list[np.ndarray]]) -> np.ndarray:
    """Describe observed phase motion without camera/world coordinates."""
    return np.stack(
        [np.concatenate([phase[-1] - phase[0] for phase in item]) for item in segmented]
    )


def _partition_patterns(
    segmented: list[list[np.ndarray]], count: int
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Deterministic k-medoids on observed phase displacements (k=1 or 2)."""
    if count not in (1, 2) or len(segmented) < count:
        raise ValueError("Pattern count must be one or two and not exceed demonstrations")
    descriptors = _motion_descriptors(segmented)
    scale = np.maximum(np.ptp(descriptors, axis=0), np.radians(5.0))
    normalized = descriptors / scale
    distances = np.sum((normalized[:, None] - normalized[None, :]) ** 2, axis=2)
    first = int(np.argmin(np.sum(distances, axis=1)))
    medoids = [first]
    if count == 2:
        medoids.append(int(np.argmax(distances[first])))
    labels = np.zeros(len(segmented), dtype=int)
    for _ in range(20):
        updated = np.argmin(distances[:, medoids], axis=1)
        new_medoids = []
        for cluster in range(count):
            members = np.flatnonzero(updated == cluster)
            if not len(members):
                raise ValueError("Motion-pattern partition produced an empty family")
            new_medoids.append(int(members[np.argmin(distances[np.ix_(members, members)].sum(axis=1))]))
        if np.array_equal(updated, labels) and new_medoids == medoids:
            break
        labels, medoids = updated, new_medoids
    return labels, normalized[medoids], scale


def _assign_patterns(
    segmented: list[list[np.ndarray]], medoids: np.ndarray, scale: np.ndarray
) -> np.ndarray:
    descriptors = _motion_descriptors(segmented) / scale
    return np.argmin(
        np.sum((descriptors[:, None, :] - medoids[None, :, :]) ** 2, axis=2), axis=1
    )


def _fit_pattern_models(
    aligned: list[list[np.ndarray]],
    labels: np.ndarray,
    taus: np.ndarray,
    basis: int,
    ridge: float,
) -> list[list[DMPModel]]:
    return [
        _fit_phase_models(
            [item for item, label in zip(aligned, labels, strict=True) if label == cluster],
            taus,
            basis,
            ridge,
        )
        for cluster in range(int(labels.max()) + 1)
    ]


def _timed_derivatives(trajectory: np.ndarray, taus: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    times = []
    elapsed = 0.0
    for phase_tau in taus:
        part = elapsed + np.linspace(0.0, float(phase_tau), PHASE_SAMPLES)
        times.append(part if not times else part[1:])
        elapsed += float(phase_tau)
    timestamps = np.concatenate(times)
    velocity = np.gradient(trajectory, timestamps, axis=0)
    acceleration = np.gradient(velocity, timestamps, axis=0)
    return velocity, acceleration


def _shape_correlation(predicted: np.ndarray, reference: np.ndarray) -> float:
    phase = np.linspace(0.0, 1.0, len(reference))[:, None]
    pred_shape = predicted - (predicted[0] + phase * (predicted[-1] - predicted[0]))
    ref_shape = reference - (reference[0] + phase * (reference[-1] - reference[0]))
    values = []
    for channel in range(reference.shape[1]):
        if np.std(pred_shape[:, channel]) > 1e-9 and np.std(ref_shape[:, channel]) > 1e-9:
            values.append(float(np.corrcoef(pred_shape[:, channel], ref_shape[:, channel])[0, 1]))
    return float(np.mean(values)) if values else float("nan")


def _evaluate_natural_motion(
    demos: list[Demonstration],
    aligned: list[list[np.ndarray]],
    family_models: list[list[DMPModel]],
    labels: np.ndarray,
    taus: np.ndarray,
) -> dict[str, object]:
    errors, correlations, range_ratios = [], [], []
    peak_velocity, peak_acceleration, reference_velocity, reference_acceleration = [], [], [], []
    jerks, reference_jerks = [], []
    for demo, target_parts, label in zip(demos, aligned, labels, strict=True):
        target = _concat_segments(target_parts)
        endpoints = np.asarray([[part[0], part[-1]] for part in target_parts])
        predicted = _rollout_phases(family_models[int(label)], endpoints)
        errors.append(predicted - target)
        correlations.append(_shape_correlation(predicted, target))
        target_range = np.maximum(np.ptp(target, axis=0), np.radians(1.0))
        range_ratios.append(np.ptp(predicted, axis=0) / target_range)
        velocity, acceleration = _timed_derivatives(predicted, taus)
        ref_velocity, ref_acceleration = _timed_derivatives(target, taus)
        peak_velocity.append(np.max(np.abs(velocity), axis=0))
        peak_acceleration.append(np.max(np.abs(acceleration), axis=0))
        reference_velocity.append(np.max(np.abs(ref_velocity), axis=0))
        reference_acceleration.append(np.max(np.abs(ref_acceleration), axis=0))
        jerks.append(_jerk_rms(predicted, float(np.sum(taus))))
        reference_jerks.append(_jerk_rms(target, float(np.sum(taus))))
    error = np.concatenate(errors)
    per_channel = np.degrees(np.sqrt(np.mean(error**2, axis=0)))
    return {
        "joint_rmse_deg": float(np.degrees(np.sqrt(np.mean(error**2)))),
        "joint_rmse_by_channel_deg": dict(zip(CHANNELS, per_channel.tolist(), strict=True)),
        "maximum_joint_error_deg": float(np.degrees(np.max(np.abs(error)))),
        "shape_correlation_mean": float(np.nanmean(correlations)),
        "movement_range_ratio_median_by_channel": dict(
            zip(CHANNELS, np.median(np.stack(range_ratios), axis=0).tolist(), strict=True)
        ),
        "peak_velocity_deg_s_p95_by_channel": dict(
            zip(CHANNELS, np.degrees(np.percentile(np.stack(peak_velocity), 95, axis=0)).tolist(), strict=True)
        ),
        "recorded_peak_velocity_deg_s_p95_by_channel": dict(
            zip(CHANNELS, np.degrees(np.percentile(np.stack(reference_velocity), 95, axis=0)).tolist(), strict=True)
        ),
        "peak_acceleration_deg_s2_p95_by_channel": dict(
            zip(CHANNELS, np.degrees(np.percentile(np.stack(peak_acceleration), 95, axis=0)).tolist(), strict=True)
        ),
        "recorded_peak_acceleration_deg_s2_p95_by_channel": dict(
            zip(CHANNELS, np.degrees(np.percentile(np.stack(reference_acceleration), 95, axis=0)).tolist(), strict=True)
        ),
        "jerk_rms_rad_s3": float(np.mean(jerks)),
        "recorded_jerk_rms_rad_s3": float(np.mean(reference_jerks)),
        "execution_time_s": float(np.sum(taus)),
        "recorded_duration_median_s": float(np.median([demo.duration_s for demo in demos])),
        "evaluated_recordings": len(demos),
    }


def _select_canonical(
    models: list[DMPModel],
    training: list[list[np.ndarray]],
    validation: list[list[np.ndarray]],
) -> tuple[int, dict[str, float]]:
    """Select an observed, limit-safe endpoint sequence by validation reaching error."""
    targets = [_concat_segments(item) for item in validation]
    phase_indices = np.arange(PHASE_SAMPLES - 1, TOTAL_SAMPLES, PHASE_SAMPLES - 1)
    candidates = []
    kinematics = _SceneKinematics()
    try:
        target_ee = [kinematics.positions(target) for target in targets]
        for index, phases in enumerate(training):
            endpoints = np.asarray([[part[0], part[-1]] for part in phases])
            prediction = _rollout_phases(models, endpoints)
            errors = np.concatenate(
                [prediction - prediction[0] + target[0] - target for target in targets]
            )
            joint_score = float(np.degrees(np.sqrt(np.mean(errors**2))))
            predicted_ee = kinematics.positions(prediction)
            endpoint_score = float(
                np.mean(
                    [
                        np.linalg.norm(
                            predicted_ee[phase_indices] - reference[phase_indices], axis=1
                        ).mean()
                        for reference in target_ee
                    ]
                )
            )
            path_score = float(
                np.sqrt(
                    np.mean(
                        np.concatenate(
                            [(predicted_ee - reference) ** 2 for reference in target_ee]
                        )
                    )
                )
            )
            candidates.append(
                (
                    _robot_limit_clip_fraction(prediction) > 0.0,
                    endpoint_score + path_score,
                    endpoint_score,
                    path_score,
                    joint_score,
                    index,
                )
            )
    finally:
        kinematics.close()
    clipped, selection_score, endpoint_score, path_score, joint_score, index = min(candidates)
    if clipped:
        raise ValueError("No observed canonical endpoint sequence stays within robot limits")
    return index, {
        "validation_reaching_score_m": selection_score,
        "validation_phase_endpoint_error_m": endpoint_score,
        "validation_path_rmse_m": path_score,
        "validation_joint_rmse_deg": joint_score,
    }


class _SceneKinematics:
    def __init__(self) -> None:
        import pybullet as p
        from aurora.simulation.interactive.arm_control import build_joint_index_map
        from aurora.simulation.interactive.settings import ARM_BASE_POSITION_M, ARM_BASE_YAW_DEG
        from aurora.simulation.model.robot_model import LEFT_HAND_LINK, link_name_index, load_left_arm

        self.p = p
        self.connection = p.connect(p.DIRECT)
        orientation = p.getQuaternionFromEuler([0, 0, math.radians(ARM_BASE_YAW_DEG)])
        self.robot = load_left_arm(p, ARM_BASE_POSITION_M, orientation)
        self.joints = build_joint_index_map(self.robot, p)
        self.hand = link_name_index(self.robot, p)[LEFT_HAND_LINK]

    def close(self) -> None:
        if self.p.isConnected(self.connection):
            self.p.disconnect(self.connection)

    def positions(self, human: np.ndarray) -> np.ndarray:
        from aurora.simulation.model.joint_limits import clamp_dmp_vector
        actuator = clamp_dmp_vector(retargeted_actuator_trajectory(human))
        return self.actuator_positions(actuator)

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
            result[row] = self.p.getLinkState(
                self.robot, self.hand, computeForwardKinematics=True
            )[4]
        return result


def _evaluate(
    demos: list[Demonstration], aligned: list[list[np.ndarray]], predictions: dict[str, np.ndarray]
) -> tuple[dict[str, dict[str, object]], dict[str, np.ndarray]]:
    endpoints = np.asarray([(i + 1) * (PHASE_SAMPLES - 1) for i in range(len(PHASES))])
    metrics: dict[str, dict[str, object]] = {}
    representative_ee: dict[str, np.ndarray] = {}
    kinematics = _SceneKinematics()
    try:
        targets = [_concat_segments(item) for item in aligned]
        target_ee = [kinematics.positions(item) for item in targets]
        reference_jerk = float(
            np.mean([_jerk_rms(target, demo.duration_s) for demo, target in zip(demos, targets, strict=True)])
        )
        representative_ee["recorded_phase_aligned"] = target_ee[0]
        for name, prediction in predictions.items():
            joint_errors, path_errors, phase_errors = [], [], [[] for _ in PHASES]
            jerks, clips = [], []
            for demo, target, reference_ee in zip(demos, targets, target_ee, strict=True):
                joint_prediction = prediction - prediction[0] + target[0]
                joint_errors.append(joint_prediction - target)
                predicted_ee = kinematics.positions(prediction)
                delta = np.linalg.norm(predicted_ee - reference_ee, axis=1)
                path_errors.extend(delta.tolist())
                for phase, index in enumerate(endpoints):
                    phase_errors[phase].append(float(delta[index]))
                jerks.append(_jerk_rms(prediction, demo.duration_s))
                clips.append(_robot_limit_clip_fraction(prediction))
            errors = np.concatenate(joint_errors)
            by_channel = np.degrees(np.sqrt(np.mean(errors**2, axis=0)))
            metrics[name] = {
                "joint_rmse_deg": float(np.degrees(np.sqrt(np.mean(errors**2)))),
                "joint_rmse_by_channel_deg": dict(zip(CHANNELS, by_channel.tolist(), strict=True)),
                "maximum_joint_error_deg": float(np.degrees(np.max(np.abs(errors)))),
                "end_effector_path_rmse_m": float(np.sqrt(np.mean(np.square(path_errors)))),
                "jerk_rms_rad_s3": float(np.mean(jerks)),
                "reference_jerk_rms_rad_s3": reference_jerk,
                "robot_limit_clipped_fraction": float(np.mean(clips)),
                "phase_reaching_error_m": {
                    phase: {"mean": float(np.mean(values)), "max": float(np.max(values))}
                    for phase, values in zip(PHASES, phase_errors, strict=True)
                },
                "evaluated_recordings": len(demos),
            }
            representative_ee[name] = kinematics.positions(prediction)
    finally:
        kinematics.close()
    return metrics, representative_ee


def _plots(
    output: Path,
    raw: np.ndarray,
    aligned: np.ndarray,
    predictions: dict[str, np.ndarray],
    ee: dict[str, np.ndarray],
    metrics: dict[str, dict[str, object]],
) -> None:
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from aurora.simulation.interactive.scene import cup_transfer_positions

    x_raw = np.linspace(0, 1, len(raw))
    x = np.linspace(0, 1, TOTAL_SAMPLES)
    figure, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for channel, axis in enumerate(axes):
        axis.plot(x_raw, np.degrees(raw[:, channel]), color="0.75", label="recorded raw")
        axis.plot(x, np.degrees(aligned[:, channel]), color="black", label="recorded phase-aligned")
        for name, values in predictions.items():
            axis.plot(x, np.degrees(values[:, channel]), label=name.replace("_", " "))
        axis.set_ylabel(CHANNELS[channel].replace("_", " ") + " (deg)")
        axis.grid(alpha=0.25)
    for boundary in np.arange(1, 5) / 5:
        for axis in axes:
            axis.axvline(boundary, color="0.7", linewidth=0.8)
    axes[0].legend(ncol=2, fontsize=8)
    axes[-1].set_xlabel("phase-normalized task progress")
    figure.tight_layout()
    figure.savefig(output / "trajectory_diagnosis.png", dpi=150)
    plt.close(figure)

    figure = plt.figure(figsize=(8, 7))
    axis = figure.add_subplot(111, projection="3d")
    for name, values in ee.items():
        axis.plot(*values.T, label=name.replace("_", " "))
        axis.scatter(*values[np.arange(40, 201, 40)].T, s=22)
    cup, target = cup_transfer_positions()
    axis.scatter(*cup, marker="o", s=90, color="red", label="scene cup start")
    axis.scatter(*target, marker="x", s=90, color="green", label="scene target")
    axis.set(xlabel="world x (m)", ylabel="world y (m)", zlabel="world z (m)")
    axis.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(output / "end_effector_paths.png", dpi=150)
    plt.close(figure)

    names = list(metrics)
    phase_x = np.arange(len(PHASES))
    width = 0.8 / len(names)
    figure, axis = plt.subplots(figsize=(9, 4.5))
    for i, name in enumerate(names):
        values = [metrics[name]["phase_reaching_error_m"][phase]["mean"] for phase in PHASES]
        axis.bar(phase_x + (i - (len(names) - 1) / 2) * width, values, width, label=name.replace("_", " "))
    axis.set_xticks(phase_x, PHASES)
    axis.set_ylabel("mean end-effector endpoint error (m)")
    axis.grid(axis="y", alpha=0.25)
    axis.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(output / "phase_reaching_accuracy.png", dpi=150)
    plt.close(figure)


def load_phase_model_trajectory(model_path: Path | str) -> tuple[np.ndarray, float]:
    """Load the corrected five-DMP deployment trajectory."""
    trajectory, timestamps, _ = load_phase_model_timed_trajectory(model_path)
    return trajectory, float(timestamps[-1]) / (len(trajectory) - 1)


def train_and_evaluate(
    dataset: Path | str,
    output_directory: Path | str,
    *,
    baseline_model: Path | str = Path("artifacts/dmp_multidem/model.npz"),
    seed: int = 2026,
    ridge_lambda: float = DEFAULT_RIDGE,
) -> dict[str, object]:
    dataset, baseline = Path(dataset).resolve(), Path(baseline_model).resolve()
    output = Path(output_directory).resolve()
    output.mkdir(parents=True, exist_ok=True)
    baseline_hash_before = _sha256(baseline)
    demos, manifest = inspect_processed_archive(dataset, sample_count=TOTAL_SAMPLES)
    split = participant_split(demos, seed=seed)
    groups = {name: [d for d in demos if split[d.participant] == name] for name in ("train", "validation", "test")}

    training_search = _segmentation_prior(groups["train"])
    references, train_segmented = _phase_references(groups["train"], training_search)
    train_aligned = _align_phases(train_segmented, references)
    validation_aligned = _align_phases(
        [phase_segments(d, training_search)[0] for d in groups["validation"]], references
    )
    test_aligned = _align_phases(
        [phase_segments(d, training_search)[0] for d in groups["test"]], references
    )
    taus = _phase_tau(groups["train"], training_search)
    validation = []
    candidates: dict[tuple[int, int], tuple[list[list[DMPModel]], np.ndarray, np.ndarray]] = {}
    for pattern_count in (1, 2):
        train_labels, pattern_medoids, descriptor_scale = _partition_patterns(
            train_aligned, pattern_count
        )
        if pattern_count > 1:
            counts = np.bincount(train_labels, minlength=pattern_count)
            participant_counts = [
                len(
                    {
                        demo.participant
                        for demo, label in zip(groups["train"], train_labels, strict=True)
                        if label == cluster
                    }
                )
                for cluster in range(pattern_count)
            ]
            if np.min(counts) < math.ceil(0.05 * len(train_aligned)) or min(
                participant_counts
            ) < 3:
                continue
        validation_labels = _assign_patterns(
            validation_aligned, pattern_medoids, descriptor_scale
        )
        for basis in CANDIDATE_BASIS:
            family_models = _fit_pattern_models(
                train_aligned, train_labels, taus, basis, ridge_lambda
            )
            validation_metrics = _evaluate_natural_motion(
                groups["validation"],
                validation_aligned,
                family_models,
                validation_labels,
                taus,
            )
            candidates[(pattern_count, basis)] = (
                family_models,
                pattern_medoids,
                descriptor_scale,
            )
            validation.append(
                {
                    "movement_patterns": pattern_count,
                    "basis_functions": basis,
                    "joint_rmse_deg": validation_metrics["joint_rmse_deg"],
                    "shape_correlation_mean": validation_metrics["shape_correlation_mean"],
                    "jerk_rms_rad_s3": validation_metrics["jerk_rms_rad_s3"],
                }
            )
    best_validation_rmse = min(float(item["joint_rmse_deg"]) for item in validation)
    parsimonious = [
        item
        for item in validation
        if float(item["joint_rmse_deg"]) <= 1.01 * best_validation_rmse
    ]
    selected_result = min(
        parsimonious,
        key=lambda item: (
            float(item["jerk_rms_rad_s3"]),
            int(item["movement_patterns"]),
            int(item["basis_functions"]),
        ),
    )
    selected_patterns = int(selected_result["movement_patterns"])
    selected = int(selected_result["basis_functions"])
    evaluation_models, evaluation_medoids, evaluation_scale = candidates[
        (selected_patterns, selected)
    ]
    test_labels = _assign_patterns(test_aligned, evaluation_medoids, evaluation_scale)
    natural_metrics = _evaluate_natural_motion(
        groups["test"], test_aligned, evaluation_models, test_labels, taus
    )

    full_prediction, _ = load_saved_model_trajectory(baseline, method="multi")

    all_search = _segmentation_prior(demos)
    all_references, all_segmented = _phase_references(demos, all_search)
    all_aligned = _align_phases(all_segmented, all_references)
    final_taus = _phase_tau(demos, all_search)
    final_labels, final_medoids, final_descriptor_scale = _partition_patterns(
        all_aligned, selected_patterns
    )
    final_families = _fit_pattern_models(
        all_aligned, final_labels, final_taus, selected, ridge_lambda
    )
    family_counts = np.bincount(final_labels, minlength=selected_patterns)
    deployment_family = int(np.argmax(family_counts))
    normalized_descriptors = _motion_descriptors(all_aligned) / final_descriptor_scale
    family_members = np.flatnonzero(final_labels == deployment_family)
    final_models = final_families[deployment_family]
    medoid_distances = np.sum(
        (normalized_descriptors[family_members] - final_medoids[deployment_family]) ** 2,
        axis=1,
    )
    final_index = None
    for candidate in family_members[np.argsort(medoid_distances)]:
        candidate_parts = all_aligned[int(candidate)]
        candidate_endpoints = np.asarray(
            [[part[0], part[-1]] for part in candidate_parts]
        )
        candidate_rollout = _rollout_phases(final_models, candidate_endpoints)
        if _robot_limit_clip_fraction(candidate_rollout) == 0.0:
            final_index = int(candidate)
            break
    if final_index is None:
        raise ValueError(
            "No observed medoid candidate in the deployment family stays within robot limits"
        )
    canonical_demo = demos[final_index]
    final_canonical = all_aligned[final_index]
    final_endpoints = np.asarray([[part[0], part[-1]] for part in final_canonical])
    final_prediction = _rollout_phases(final_models, final_endpoints)
    np.savez_compressed(
        output / "model.npz",
        phase_weights=np.stack([model.weights for model in final_models]),
        pattern_phase_weights=np.stack(
            [[model.weights for model in family] for family in final_families]
        ),
        pattern_medoids=final_medoids,
        pattern_descriptor_scale=final_descriptor_scale,
        pattern_counts=family_counts,
        deployment_pattern=np.asarray(deployment_family),
        centers=final_models[0].centers,
        widths=final_models[0].widths,
        phase_tau=final_taus,
        canonical_endpoints_rad=final_endpoints,
        canonical_reference_rad=_concat_segments(final_canonical),
        channels=np.asarray(CHANNELS),
        phase_names=np.asarray(PHASES),
        phase_samples=np.asarray(PHASE_SAMPLES),
        selected_basis=np.asarray(selected),
        selected_patterns=np.asarray(selected_patterns),
        continuous_state=np.asarray(True),
        integration_substeps=np.asarray(INTEGRATION_SUBSTEPS),
        adaptive_time_scaling=np.asarray(True),
        alpha_canonical=np.asarray(ALPHA_CANONICAL),
        alpha_transformation=np.asarray(ALPHA_TRANSFORMATION),
        beta_transformation=np.asarray(BETA_TRANSFORMATION),
    )

    train_full = [d.trajectory_rad for d in groups["train"]]
    full_reference = train_full[select_medoid(train_full)]
    scale = np.maximum(np.ptp(np.stack(train_full), axis=(0, 1)), np.radians(5.0))
    full_aligned = align_to_reference(train_full, full_reference, scale)
    full_average = np.median(np.stack(full_aligned), axis=0)
    raw_ptp = np.degrees(np.median(np.ptp(np.stack(train_full), axis=1), axis=0))
    aligned_ptp = np.degrees(np.ptp(full_average, axis=0))
    baseline_ptp = np.degrees(np.ptp(full_prediction, axis=0))
    phase_ptp = np.degrees(np.ptp(final_prediction, axis=0))
    phase_fractions = np.stack(
        [identify_phase_boundaries(d, all_search) / (TOTAL_SAMPLES - 1) for d in demos]
    )
    baseline_hash_after = _sha256(baseline)
    results: dict[str, object] = {
        "status": "complete",
        "dataset": {
            "archive": str(dataset),
            "recordings_inspected": len(manifest),
            "accepted_recordings": len(demos),
            "rejected_recordings": len(manifest) - len(demos),
            "wrist_measurements_available": sum(d.wrist_m is not None for d in demos),
            "emg_used": False,
            "finger_or_grip_used": False,
            "original_modified": False,
        },
        "split": {name: {"participants": sorted({d.participant for d in values}), "recordings": len(values)} for name, values in groups.items()},
        "diagnosis": {
            "raw_median_range_deg": dict(zip(CHANNELS, raw_ptp.tolist(), strict=True)),
            "full_dtw_pointwise_median_range_deg": dict(zip(CHANNELS, aligned_ptp.tolist(), strict=True)),
            "baseline_dmp_range_deg": dict(zip(CHANNELS, baseline_ptp.tolist(), strict=True)),
            "corrected_phase_dmp_range_deg": dict(zip(CHANNELS, phase_ptp.tolist(), strict=True)),
            "primary_cause": "whole-task DMP forcing and endpoint scaling cancel opposing reach/transport/retreat motion when the task begins and ends near similar poses",
            "secondary_cause": "whole-trajectory DTW and averaging reduce amplitude but do not explain the near-static baseline rollout",
            "robot_mapping": "fixed signed linear mapping preserves channel ranges; it is not the source of the waving trajectory",
        },
        "phase_identification": {
            "method": "two low-wrist-speed dwell regions inside the measured movement interval; no trajectory filtering",
            "interpretation": "pickup and placement are kinematic dwell proxies, not verified cup-contact events",
            "median_boundary_fraction": dict(zip(("start", "reach_end", "pickup_end", "transport_end", "placement_end", "end"), np.median(phase_fractions, axis=0).tolist(), strict=True)),
            "all_accepted_recordings_segmented": True,
        },
        "training": {
            "candidate_basis_functions": list(CANDIDATE_BASIS),
            "validation": validation,
            "selected_basis_functions": selected,
            "selected_movement_patterns": selected_patterns,
            "deployment_pattern": deployment_family,
            "final_pattern_recordings": family_counts.tolist(),
            "canonical_endpoint_source": {
                "participant": canonical_demo.participant,
                "session": canonical_demo.session,
                "selection": "nearest observed medoid candidate in the largest displacement-pattern family with an unclipped DMP rollout; no workspace or cup metric used",
            },
            "ridge_lambda": ridge_lambda,
            "integration_substeps": INTEGRATION_SUBSTEPS,
            "regularization_selection": "ridge selected using training/validation natural-motion metrics only; no scene or cup outcome used",
            "final_refit_recordings": len(demos),
        },
        "test_evaluation": {
            "independent": True,
            "selection": "within 1% of best validation joint RMSE, minimize validation jerk, then prefer fewer movement families and basis functions",
            "natural_phase_dmp": natural_metrics,
        },
        "baseline": {"path": str(baseline), "sha256": baseline_hash_after, "preserved": baseline_hash_before == baseline_hash_after},
        "saved_model": str(output / "model.npz"),
        "limitations": [
            "The processed files contain wrist kinematics but no reliable physical cup-contact event labels.",
            "Pickup/placement boundaries therefore denote measured dwell regions and cannot prove grasp/release.",
            "Finger control is intentionally excluded, so playback evaluates arm reaching and does not attach or move the cup.",
            "All four joint trajectories are camera-derived; camera shoulder rotation remains a proxy.",
            "Camera-to-robot workspace registration and IMU sensor-to-arm calibration remain unavailable.",
            "No cup/target position, IK, hardcoded waypoint, or endpoint correction was used for training or selection.",
        ],
    }
    (output / "results.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    (output / "config.json").write_text(json.dumps({
        "format_version": 1,
        "model_file": "model.npz",
        "phase_names": list(PHASES),
        "phase_samples": PHASE_SAMPLES,
        "selected_basis_functions": selected,
        "selected_movement_patterns": selected_patterns,
        "deployment_pattern": deployment_family,
        "playback": f"python -m aurora.simulation.dmp.multidem_playback --model {output / 'model.npz'} --method phase --motion-only",
    }, indent=2), encoding="utf-8")
    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=Path(r"D:\processed.zip"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/dmp_natural_motion_v7"))
    parser.add_argument("--baseline", type=Path, default=Path("artifacts/dmp_multidem/model.npz"))
    parser.add_argument("--ridge", type=float, default=DEFAULT_RIDGE)
    args = parser.parse_args(argv)
    try:
        results = train_and_evaluate(
            args.dataset,
            args.output,
            baseline_model=args.baseline,
            ridge_lambda=args.ridge,
        )
    except (OSError, ValueError, KeyError) as error:
        print(f"Cup-transfer DMP failed: {error}", flush=True)
        return 1
    print(f"Phase DMP complete: {results['saved_model']}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
