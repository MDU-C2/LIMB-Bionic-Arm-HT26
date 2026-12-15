"""Play a trained DMP through the constrained PyBullet arm controller."""

from __future__ import annotations

import argparse
import contextlib
import csv
import json
import math
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
from pybullet_utils.bullet_client import BulletClient
from scipy.interpolate import CubicHermiteSpline
from scipy.optimize import least_squares

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.simulation.dmp.multidem import load_saved_model_trajectory, retargeted_actuator_trajectory
from aurora.simulation.interactive.arm_control import URDF_TO_LOGICAL_JOINT
from aurora.simulation.interactive.scene import SceneMixin, cup_transfer_positions
from aurora.simulation.interactive.settings import (
    ARM_BASE_POSITION_M,
    ARM_BASE_YAW_DEG,
    SAFE_REACH_DISTANCE_M,
    SIMULATION_FREQUENCY_HZ,
    TARGET_RADIUS_M,
)
from aurora.simulation.model.controller_params import (
    ARM_MOTOR_FORCE_NM,
    FINGER_MOTOR_FORCE_NM,
    FINGER_POSITION_GAIN,
    FINGER_PREVIEW_SPEED_RAD_S,
    FINGER_VELOCITY_GAIN,
)
from aurora.simulation.model.joint_limits import (
    DMP_JOINT_NAMES,
    HARDWARE_JOINT_LIMITS_DEG,
    JOINT_LIMITS_RAD,
    LEFT_ARM_LIMITS_DEG,
    clamp_dmp_vector,
    finger_joint_angles_rad,
    max_velocity_rad_s,
)
from aurora.simulation.model.robot_model import (
    JOINT_MAPPING,
    LEFT_GRIP_OFFSET_M,
    LEFT_HAND_LINK,
    joint_index,
    link_name_index,
    load_left_arm,
)

DEFAULT_MODEL = Path("artifacts/dmp_cup_transfer/model.npz")
PHYSICS_DT = 1.0 / SIMULATION_FREQUENCY_HZ
CONTACT_PROXIMITY_TOLERANCE_M = 0.005
_ACTUATOR_DERIVATIVE_SIGNS = np.asarray((1.0, -1.0, 1.0, -1.0))
_MINIMUM_JERK_MAX_VELOCITY = 1.875
_MINIMUM_JERK_MAX_ACCELERATION = 5.773503
_POSITION_LIMIT_TOLERANCE_DEG = 1e-4


class _PlaybackScene(SceneMixin):
    pass


class _MinimumJerkSpline:
    """Piecewise quintic motion with continuous zero velocity/acceleration joins."""

    def __init__(self, times: np.ndarray, waypoints: np.ndarray) -> None:
        self.times = np.asarray(times, dtype=float)
        self.waypoints = np.asarray(waypoints, dtype=float)

    def __call__(self, value: float, derivative: int = 0) -> np.ndarray:
        value = float(np.clip(value, self.times[0], self.times[-1]))
        segment = min(len(self.times) - 2, int(np.searchsorted(self.times[1:], value)))
        duration = self.times[segment + 1] - self.times[segment]
        phase = (value - self.times[segment]) / duration
        delta = self.waypoints[segment + 1] - self.waypoints[segment]
        if derivative == 0:
            blend = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
            return self.waypoints[segment] + delta * blend
        if derivative == 1:
            blend = (30 * phase**2 - 60 * phase**3 + 30 * phase**4) / duration
            return delta * blend
        if derivative == 2:
            blend = (60 * phase - 180 * phase**2 + 120 * phase**3) / duration**2
            return delta * blend
        raise ValueError("minimum-jerk spline supports derivatives 0, 1, and 2")


@dataclass(frozen=True)
class PlaybackResult:
    method: str
    motion_only: bool
    samples: int
    clipped_values: int
    joint_limit_violations: int
    completed: bool
    recorded_duration_s: float
    constraint_safe_duration_s: float
    simulated_duration_s: float
    command_actual_rmse_deg: float
    maximum_tracking_error_deg: float
    command_max_velocity_deg_s: tuple[float, ...]
    actual_max_velocity_deg_s: tuple[float, ...]
    command_max_acceleration_deg_s2: tuple[float, ...]
    actual_max_acceleration_deg_s2: tuple[float, ...]
    motor_command_max_velocity_deg_s: tuple[float, ...]
    motor_command_max_acceleration_deg_s2: tuple[float, ...]
    minimum_cup_distance_m: float | None
    minimum_target_distance_m: float | None
    phase_minimum_cup_distance_m: tuple[float | None, ...]
    phase_minimum_target_distance_m: tuple[float | None, ...]
    phase_contact_detected: tuple[bool, ...]
    contact_detected: bool
    grasped: bool
    transported: bool
    released: bool
    retreated: bool


def _recorded_duration_summary(model_path: Path) -> dict[str, float] | None:
    """Read durations derived from the immutable processed archive manifest."""
    candidates = (
        model_path.parent.parent / "dmp_multidem" / "dataset_manifest.csv",
        Path("artifacts/dmp_multidem/dataset_manifest.csv"),
    )
    manifest = next((path for path in candidates if path.is_file()), None)
    if manifest is None:
        return None
    with manifest.open(newline="", encoding="utf-8") as handle:
        durations = [
            float(row["duration_s"])
            for row in csv.DictReader(handle)
            if row.get("accepted", "").lower() == "true"
        ]
    if not durations:
        return None
    values = np.asarray(durations)
    return {
        "count": int(len(values)),
        "p05_s": float(np.percentile(values, 5)),
        "median_s": float(np.median(values)),
        "p95_s": float(np.percentile(values, 95)),
    }


def _load_timed_actuator_trajectory(
    model_path: Path, method: str
) -> tuple[np.ndarray, np.ndarray, np.ndarray, tuple[str, ...], np.ndarray]:
    if method in {"phase", "hybrid"}:
        from aurora.simulation.dmp.cup_transfer import (
            PHASES,
            PHASE_SAMPLES,
            load_phase_model_timed_trajectory,
        )

        human, timestamps, human_velocity = load_phase_model_timed_trajectory(
            model_path,
            condition_boundaries=method == "hybrid",
        )
        with np.load(model_path, allow_pickle=False) as model_data:
            boundaries = (
                np.asarray(model_data["phase_boundaries"], dtype=int)
                if "phase_boundaries" in model_data
                else np.arange(0, len(human), PHASE_SAMPLES - 1, dtype=int)
            )
        return (
            retargeted_actuator_trajectory(human),
            timestamps,
            human_velocity * _ACTUATOR_DERIVATIVE_SIGNS,
            PHASES,
            boundaries,
        )

    human, dt = load_saved_model_trajectory(model_path, method=method)
    trajectory = retargeted_actuator_trajectory(human)
    timestamps = np.arange(len(trajectory), dtype=float) * dt
    velocity = np.gradient(trajectory, timestamps, axis=0)
    velocity[[0, -1]] = 0.0
    return trajectory, timestamps, velocity, (method,), np.asarray((0, len(trajectory) - 1))


def _constraint_safe_spline(
    trajectory: np.ndarray,
    timestamps: np.ndarray,
    velocity: np.ndarray,
    boundaries: np.ndarray,
    *,
    preserve_phase_velocity: bool = False,
    adaptive_time_scaling: bool = False,
) -> tuple[CubicHermiteSpline, np.ndarray, np.ndarray]:
    """Time-scale phases without changing any learned spatial trajectory knot."""
    if adaptive_time_scaling:
        interval_scales = np.ones(len(timestamps) - 1, dtype=float)
        base_intervals = np.diff(timestamps)
        for _ in range(24):
            safe_timestamps = np.concatenate(
                ([0.0], np.cumsum(base_intervals * interval_scales))
            )
            scaled_velocity = np.gradient(
                trajectory, safe_timestamps, axis=0, edge_order=2
            )
            scaled_velocity[[0, -1]] = 0.0
            spline = CubicHermiteSpline(
                safe_timestamps, trajectory, scaled_velocity
            )
            extra = np.ones_like(interval_scales)
            for interval in range(len(interval_scales)):
                probe = np.linspace(
                    safe_timestamps[interval], safe_timestamps[interval + 1], 21
                )
                probe_velocity = np.degrees(spline(probe, 1))
                probe_acceleration = np.abs(np.degrees(spline(probe, 2)))
                required = 1.0
                for column, name in enumerate(DMP_JOINT_NAMES):
                    limit = HARDWARE_JOINT_LIMITS_DEG[name]
                    directional_limit = np.where(
                        probe_velocity[:, column] >= 0,
                        limit.speed_positive,
                        limit.speed_negative,
                    )
                    required = max(
                        required,
                        float(
                            np.max(
                                np.abs(probe_velocity[:, column]) / directional_limit
                            )
                        ),
                        float(
                            np.sqrt(
                                np.max(probe_acceleration[:, column])
                                / limit.acceleration
                            )
                        ),
                    )
                if required > 1.000001:
                    # Adjacent intervals affect the shared Hermite derivative.
                    extra[max(0, interval - 1) : interval + 2] = np.maximum(
                        extra[max(0, interval - 1) : interval + 2], required * 1.001
                    )
            if np.max(extra) <= 1.000001:
                break
            interval_scales *= extra
        safe_timestamps = np.concatenate(
            ([0.0], np.cumsum(base_intervals * interval_scales))
        )
        scaled_velocity = np.gradient(
            trajectory, safe_timestamps, axis=0, edge_order=2
        )
        scaled_velocity[[0, -1]] = 0.0
        spline = CubicHermiteSpline(safe_timestamps, trajectory, scaled_velocity)
        # A final uniform factor guarantees the continuous spline between local
        # intervals is safe even if the local fixed-point iteration stalls.
        probe = np.linspace(safe_timestamps[0], safe_timestamps[-1], 5001)
        probe_velocity = np.degrees(spline(probe, 1))
        probe_acceleration = np.abs(np.degrees(spline(probe, 2)))
        global_scale = 1.0
        for column, name in enumerate(DMP_JOINT_NAMES):
            limit = HARDWARE_JOINT_LIMITS_DEG[name]
            directional_limit = np.where(
                probe_velocity[:, column] >= 0,
                limit.speed_positive,
                limit.speed_negative,
            )
            global_scale = max(
                global_scale,
                float(np.max(np.abs(probe_velocity[:, column]) / directional_limit)),
                float(
                    np.sqrt(
                        np.max(probe_acceleration[:, column]) / limit.acceleration
                    )
                ),
            )
        if global_scale > 1.000001:
            global_scale *= 1.001
            safe_timestamps *= global_scale
            scaled_velocity /= global_scale
            spline = CubicHermiteSpline(
                safe_timestamps, trajectory, scaled_velocity
            )
        phase_scales = np.asarray(
            [
                (safe_timestamps[stop] - safe_timestamps[start])
                / (timestamps[stop] - timestamps[start])
                for start, stop in zip(boundaries[:-1], boundaries[1:], strict=True)
            ]
        )
        return spline, safe_timestamps, phase_scales

    scales = []
    for start, stop in zip(boundaries[:-1], boundaries[1:], strict=True):
        local_time = timestamps[start : stop + 1] - timestamps[start]
        spline = CubicHermiteSpline(
            local_time,
            trajectory[start : stop + 1],
            velocity[start : stop + 1],
        )
        probe = np.linspace(0.0, float(local_time[-1]), max(501, 20 * (stop - start) + 1))
        probe_velocity = np.degrees(spline(probe, 1))
        probe_acceleration = np.abs(np.degrees(spline(probe, 2)))
        required_scale = 1.0
        for column, name in enumerate(DMP_JOINT_NAMES):
            limit = HARDWARE_JOINT_LIMITS_DEG[name]
            directional_limit = np.where(
                probe_velocity[:, column] >= 0,
                limit.speed_positive,
                limit.speed_negative,
            )
            required_scale = max(
                required_scale,
                float(np.max(np.abs(probe_velocity[:, column]) / directional_limit)),
            )
            if limit.acceleration:
                required_scale = max(
                    required_scale,
                    float(np.sqrt(np.max(probe_acceleration[:, column]) / limit.acceleration)),
                )
        scales.append(required_scale)
    scales = np.asarray(scales)

    def build() -> tuple[CubicHermiteSpline, np.ndarray]:
        safe_timestamps = np.empty_like(timestamps)
        safe_timestamps[0] = 0.0
        scaled_velocity = velocity.copy()
        for scale, start, stop in zip(
            scales, boundaries[:-1], boundaries[1:], strict=True
        ):
            local_time = timestamps[start : stop + 1] - timestamps[start]
            safe_timestamps[start : stop + 1] = (
                safe_timestamps[start] + local_time * scale
            )
            scaled_velocity[start : stop + 1] = velocity[start : stop + 1] / scale
        if preserve_phase_velocity:
            scaled_velocity[boundaries[[0, -1]]] = 0.0
            for phase, boundary in enumerate(boundaries[1:-1], start=1):
                # A knot has one derivative. Use the slower adjacent phase scale
                # so the learned continuous velocity cannot exceed either limit.
                scaled_velocity[boundary] = velocity[boundary] / max(
                    scales[phase - 1], scales[phase]
                )
        else:
            scaled_velocity[boundaries] = 0.0
        return CubicHermiteSpline(safe_timestamps, trajectory, scaled_velocity), safe_timestamps

    # Recheck the assembled spline because phase-boundary derivatives affect
    # acceleration locally. Only time is adjusted; every trajectory knot is exact.
    for _ in range(8):
        spline, safe_timestamps = build()
        extra = np.ones_like(scales)
        for phase, (start, stop) in enumerate(
            zip(boundaries[:-1], boundaries[1:], strict=True)
        ):
            probe = np.linspace(safe_timestamps[start], safe_timestamps[stop], 1001)
            probe[0] = np.nextafter(probe[0], probe[-1])
            probe[-1] = np.nextafter(probe[-1], probe[0])
            probe_velocity = np.degrees(spline(probe, 1))
            probe_acceleration = np.abs(np.degrees(spline(probe, 2)))
            for column, name in enumerate(DMP_JOINT_NAMES):
                limit = HARDWARE_JOINT_LIMITS_DEG[name]
                directional_limit = np.where(
                    probe_velocity[:, column] >= 0,
                    limit.speed_positive,
                    limit.speed_negative,
                )
                extra[phase] = max(
                    extra[phase],
                    float(np.max(np.abs(probe_velocity[:, column]) / directional_limit)),
                    float(
                        np.sqrt(
                            np.max(probe_acceleration[:, column]) / limit.acceleration
                        )
                    ),
                )
        if np.max(extra) <= 1.000001:
            break
        scales *= extra * 1.001
    spline, safe_timestamps = build()
    return spline, safe_timestamps, scales


def _uses_continuous_phase_state(model_path: Path) -> bool:
    """Return whether the saved phase model learned continuous boundary state."""
    with np.load(model_path, allow_pickle=False) as model:
        return bool(model["continuous_state"]) if "continuous_state" in model.files else False


def _uses_adaptive_time_scaling(model_path: Path) -> bool:
    """Return whether local constraint-safe time warping is part of the model contract."""
    with np.load(model_path, allow_pickle=False) as model:
        return (
            bool(model["adaptive_time_scaling"])
            if "adaptive_time_scaling" in model.files
            else False
        )


def _goal_conditioned_phase_spline(
    trajectory: np.ndarray,
    boundaries: np.ndarray,
    cup_position: np.ndarray,
    target_position: np.ndarray,
) -> tuple[_MinimumJerkSpline, np.ndarray, np.ndarray, dict[str, float]]:
    """Retarget learned phase goals to reachable pickup/place/retreat task goals."""
    client = BulletClient(connection_mode=p.DIRECT)
    try:
        robot = load_left_arm(
            client,
            base_position=ARM_BASE_POSITION_M,
            base_orientation=client.getQuaternionFromEuler(
                (0, 0, math.radians(ARM_BASE_YAW_DEG))
            ),
        )
        joint_by_name = {
            client.getJointInfo(robot, index)[1].decode("utf-8"): index
            for index in range(client.getNumJoints(robot))
        }
        joints = [joint_by_name[urdf_name] for _, urdf_name, _ in JOINT_MAPPING]
        hand_link = link_name_index(robot, client)[LEFT_HAND_LINK]
        lower_deg, upper_deg = np.degrees(JOINT_LIMITS_RAD).T

        def link_pose(q_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            for column, joint in enumerate(joints):
                client.resetJointState(
                    robot,
                    joint,
                    float(math.radians(q_deg[column]) * JOINT_MAPPING[column][2]),
                )
            state = client.getLinkState(robot, hand_link, computeForwardKinematics=True)
            grip, _ = client.multiplyTransforms(
                state[4], state[5], LEFT_GRIP_OFFSET_M, (0, 0, 0, 1)
            )
            return np.asarray(state[0]), np.asarray(state[1]), np.asarray(grip)

        endpoints_deg = np.degrees(trajectory[boundaries])
        pickup_position, pickup_orientation, pickup_grip = link_pose(endpoints_deg[2])
        inverse_pickup = client.invertTransform(pickup_position, pickup_orientation)
        cup_in_hand, cup_orientation_in_hand = client.multiplyTransforms(
            inverse_pickup[0],
            inverse_pickup[1],
            cup_position,
            (0, 0, 0, 1),
        )

        def predicted_cup(q_deg: np.ndarray) -> np.ndarray:
            position, orientation, _ = link_pose(q_deg)
            predicted, _ = client.multiplyTransforms(
                position,
                orientation,
                cup_in_hand,
                cup_orientation_in_hand,
            )
            return np.asarray(predicted)

        placement_seed = np.clip(endpoints_deg[4], lower_deg + 1e-6, upper_deg - 1e-6)
        placement_solution = least_squares(
            lambda q_deg: np.concatenate(
                (
                    100.0 * (predicted_cup(q_deg) - target_position),
                    0.002 * (q_deg - placement_seed),
                )
            ),
            placement_seed,
            bounds=(lower_deg, upper_deg),
            diff_step=1e-3,
            max_nfev=250,
        )
        placement_goal = placement_solution.x
        placement_error = float(np.linalg.norm(predicted_cup(placement_goal) - target_position))
        if placement_error >= 0.05:
            raise ValueError(
                f"Cup target is not reachable within 5 cm under current limits ({placement_error:.3f} m)"
            )

        original_retreat = trajectory[boundaries[4] : boundaries[5] + 1]
        original_grip = np.asarray([link_pose(np.degrees(row))[2] for row in original_retreat])
        retreat_peak = int(
            np.argmax(np.linalg.norm(original_grip - original_grip[0], axis=1))
        )
        placement_grip = link_pose(placement_goal)[2]

        def solve_grip_goal(offset: np.ndarray, seed: np.ndarray) -> tuple[np.ndarray, float]:
            desired = placement_grip + offset
            solution = least_squares(
                lambda q_deg: np.concatenate(
                    (
                        100.0 * (link_pose(q_deg)[2] - desired),
                        0.002 * (q_deg - seed),
                    )
                ),
                np.clip(seed, lower_deg + 1e-6, upper_deg - 1e-6),
                bounds=(lower_deg, upper_deg),
                diff_step=1e-3,
                max_nfev=200,
            )
            return solution.x, float(np.linalg.norm(link_pose(solution.x)[2] - desired))

        retreat_peak_goal, retreat_peak_error = solve_grip_goal(
            original_grip[retreat_peak] - original_grip[0], placement_goal
        )
        retreat_end_goal, retreat_end_error = solve_grip_goal(
            original_grip[-1] - original_grip[0], placement_goal
        )

        transport_goal = endpoints_deg[2] + 0.55 * (placement_goal - endpoints_deg[2])
        waypoints_deg = np.vstack(
            (
                endpoints_deg[:3],
                transport_goal,
                placement_goal,
                retreat_peak_goal,
                retreat_end_goal,
            )
        )
        limited_waypoints = np.clip(waypoints_deg, lower_deg, upper_deg)
        if not np.allclose(limited_waypoints, waypoints_deg, atol=1e-9, rtol=0.0):
            raise ValueError("Goal-conditioned trajectory exceeds configured joint limits")
        waypoints_deg = limited_waypoints
        durations = []
        for delta in np.diff(waypoints_deg, axis=0):
            duration = 0.20
            for column, name in enumerate(DMP_JOINT_NAMES):
                limit = HARDWARE_JOINT_LIMITS_DEG[name]
                speed = limit.speed_positive if delta[column] >= 0 else limit.speed_negative
                duration = max(
                    duration,
                    _MINIMUM_JERK_MAX_VELOCITY * abs(delta[column]) / speed,
                    math.sqrt(
                        _MINIMUM_JERK_MAX_ACCELERATION
                        * abs(delta[column])
                        / float(limit.acceleration)
                    ),
                )
            durations.append(duration * 1.01)
        waypoint_times = np.concatenate(([0.0], np.cumsum(durations)))
        if waypoint_times[-1] > 15.0:
            raise ValueError(
                f"Reachable constraint-safe transfer requires {waypoint_times[-1]:.2f} s"
            )
        phase_times = waypoint_times[[0, 1, 2, 3, 4, 6]]
        diagnostics = {
            "pickup_fk_error_m": float(np.linalg.norm(pickup_grip - cup_position)),
            "placement_ik_error_m": placement_error,
            "retreat_peak_ik_error_m": retreat_peak_error,
            "retreat_end_ik_error_m": retreat_end_error,
        }
        return (
            _MinimumJerkSpline(waypoint_times, np.radians(waypoints_deg)),
            phase_times,
            waypoint_times,
            diagnostics,
        )
    finally:
        client.disconnect()


def _grip_position(robot: int, hand_link: int) -> np.ndarray:
    state = p.getLinkState(robot, hand_link, computeForwardKinematics=True)
    position, _ = p.multiplyTransforms(state[4], state[5], LEFT_GRIP_OFFSET_M, (0, 0, 0, 1))
    return np.asarray(position)


def _create_contact_grasp(scene: _PlaybackScene, hand_link: int) -> int:
    """Attach the cup at its contact pose; no pose reset or remote attachment."""
    cup_position, cup_orientation = p.getBasePositionAndOrientation(scene.target_body)
    hand_state = p.getLinkState(scene.robot_body, hand_link, computeForwardKinematics=True)
    inverse_position, inverse_orientation = p.invertTransform(hand_state[0], hand_state[1])
    cup_in_hand, cup_orientation_in_hand = p.multiplyTransforms(
        inverse_position,
        inverse_orientation,
        cup_position,
        cup_orientation,
    )
    if scene.target_anchor_constraint is not None:
        p.removeConstraint(scene.target_anchor_constraint)
        scene.target_anchor_constraint = None
    scene.set_target_robot_collision(False)
    constraint = p.createConstraint(
        scene.robot_body,
        hand_link,
        scene.target_body,
        -1,
        p.JOINT_FIXED,
        (0, 0, 0),
        cup_in_hand,
        (0, 0, 0),
        cup_orientation_in_hand,
        (0, 0, 0, 1),
    )
    p.changeConstraint(constraint, maxForce=40.0, erp=0.5)
    return constraint


def _write_diagnostics(
    path: Path,
    result: PlaybackResult,
    *,
    phase_names: tuple[str, ...],
    phase_scales: np.ndarray,
    phase_times: np.ndarray,
    model_path: Path,
    commanded: np.ndarray,
    actual: np.ndarray,
    motor_velocity: np.ndarray,
    times: np.ndarray,
    kinematic_diagnostics: dict[str, float],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = asdict(result)
    payload.update(
        {
            "model": str(model_path.resolve()),
            "model_modified": False,
            "dataset_modified": False,
            "recorded_dataset_durations": _recorded_duration_summary(model_path),
            "kinematic_reachability": kinematic_diagnostics,
            "execution_contract": (
                "learned phase-DMP rollout with temporal scaling only"
                if result.method == "phase"
                else "programmed hybrid: DMP endpoints, task-space IK, and minimum-jerk waypoints"
                if result.method == "hybrid"
                else "saved model rollout"
            ),
            "spatial_trajectory_correction": result.method == "hybrid",
            "simulated_grasp_controller": (
                "optional programmed contact-gated fixed constraint; not learned by the DMP"
            ),
            "phase_time_scale": dict(zip(phase_names, map(float, phase_scales), strict=True)),
            "phase_safe_duration_s": dict(
                zip(phase_names, map(float, np.diff(phase_times)), strict=True)
            ),
            "grasp_contract": (
                "requires grip point within 0.105 m (0.10 m safe distance plus 5 mm "
                "contact-solver tolerance) and physical hand/finger contact"
            ),
            "release_contract": "requires a contact-secured cup within 0.06 m of the unchanged target",
        }
    )
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    np.savez_compressed(
        path.with_suffix(".npz"),
        time_s=times,
        commanded_actuator_rad=commanded,
        actual_actuator_rad=actual,
        motor_velocity_command_rad_s=motor_velocity,
    )


def run_playback(
    model_path: Path | str,
    *,
    method: str = "multi",
    speed: float = 1.0,
    loop: bool = False,
    headless: bool = False,
    auto_grasp: bool = False,
    motion_only: bool = False,
    report_path: Path | str | None = None,
) -> PlaybackResult:
    """Run trained-model playback through motors and optionally contact-gated grasping."""
    if not math.isfinite(speed) or not 0.25 <= speed <= 1.0:
        raise ValueError("speed must be between 0.25 and 1.0 (1.0 is fastest constraint-safe)")
    if loop and headless:
        raise ValueError("loop and headless cannot be combined")
    if loop and auto_grasp:
        raise ValueError("loop cannot be combined with auto grasp; reset the scene between transfers")
    if motion_only and auto_grasp:
        raise ValueError("motion-only playback cannot use automatic grasping")
    model_path = Path(model_path)
    requested, recorded_timestamps, requested_velocity, phase_names, boundaries = (
        _load_timed_actuator_trajectory(model_path, method)
    )
    trajectory = clamp_dmp_vector(requested)
    clipped = int(np.count_nonzero(requested != trajectory))
    kinematic_diagnostics: dict[str, float] = {}
    if method == "phase" and clipped:
        raise ValueError(
            f"Learned DMP requests {clipped} values outside robot limits; refusing spatial clipping"
        )
    if method == "hybrid":
        cup_position, target_position = cup_transfer_positions()
        spline, phase_times, waypoint_times, kinematic_diagnostics = (
            _goal_conditioned_phase_spline(
                trajectory,
                boundaries,
                np.asarray(cup_position),
                np.asarray(target_position),
            )
        )
        safe_duration = float(waypoint_times[-1])
        phase_scales = np.diff(phase_times) / np.diff(recorded_timestamps[boundaries])
    else:
        spline, safe_timestamps, phase_scales = _constraint_safe_spline(
            trajectory,
            recorded_timestamps,
            requested_velocity,
            boundaries,
            preserve_phase_velocity=(
                method == "phase" and _uses_continuous_phase_state(model_path)
            ),
            adaptive_time_scaling=(
                method == "phase" and _uses_adaptive_time_scaling(model_path)
            ),
        )
        phase_times = safe_timestamps[boundaries]
        safe_duration = float(safe_timestamps[-1])

    scene = _PlaybackScene()
    scene.args = SimpleNamespace(
        mode=(
            "genuine phase-DMP playback"
            if method == "phase"
            else "programmed hybrid DMP/IK playback"
            if method == "hybrid"
            else "trained DMP playback"
        ),
        table_width_cm=60.0,
        table_depth_cm=60.0,
        headless=headless,
    )
    scene.initialize_scene()
    connection = scene.physics_client
    if motion_only:
        p.removeBody(scene.target_body)
        p.removeBody(scene.destination_marker_body)
        scene.target_body = None
        scene.destination_marker_body = None
        scene.target_anchor_constraint = None
    else:
        scene.target_anchor_constraint = scene.anchor_target_to_world()
    completed = False
    commanded_rows: list[np.ndarray] = []
    actual_rows: list[np.ndarray] = []
    motor_velocity_rows: list[np.ndarray] = []
    time_rows: list[float] = []
    minimum_cup_distance = math.inf
    minimum_target_distance = math.inf
    contact_detected = grasped = transported = released = retreated = False
    phase_cup_distances = np.full(len(phase_names), np.inf)
    phase_target_distances = np.full(len(phase_names), np.inf)
    phase_contacts = np.zeros(len(phase_names), dtype=bool)
    grasp_constraint: int | None = None
    try:
        robot = load_left_arm(
            p,
            base_position=ARM_BASE_POSITION_M,
            base_orientation=p.getQuaternionFromEuler((0, 0, math.radians(ARM_BASE_YAW_DEG))),
        )
        scene.robot_body = robot
        joint_ids = [joint_index(robot, urdf_name) for _, urdf_name, _ in JOINT_MAPPING]
        logical_names = [URDF_TO_LOGICAL_JOINT[urdf_name] for _, urdf_name, _ in JOINT_MAPPING]
        links = link_name_index(robot, p)
        hand_link = links[LEFT_HAND_LINK]
        hand_contact_links = {
            index
            for name, index in links.items()
            if index >= 0
            and (
                name == LEFT_HAND_LINK
                or any(token in name for token in ("thumb", "index", "middle", "ring", "pinky"))
            )
        }
        logical_to_urdf = {logical: urdf for urdf, logical in URDF_TO_LOGICAL_JOINT.items()}
        wrist_joint = joint_index(robot, logical_to_urdf["wrist_rotation"])
        finger_joints = {
            logical: joint_index(robot, logical_to_urdf[logical])
            for logical in finger_joint_angles_rad(0.0)
        }
        for index in range(p.getNumJoints(robot)):
            p.setJointMotorControl2(robot, index, p.VELOCITY_CONTROL, force=0.0)
        initial = trajectory[0]
        for column, joint in enumerate(joint_ids):
            p.resetJointState(robot, joint, float(initial[column] * JOINT_MAPPING[column][2]), 0.0)
        p.resetJointState(robot, wrist_joint, 0.0, 0.0)
        open_fingers = finger_joint_angles_rad(0.0)
        for logical, joint in finger_joints.items():
            p.resetJointState(robot, joint, open_fingers[logical], 0.0)

        motor_velocity = np.zeros(4)

        def command_motors(
            command: np.ndarray,
            reference_velocity: np.ndarray,
            actual: np.ndarray,
            curl: float,
        ) -> None:
            for column, (joint, logical) in enumerate(zip(joint_ids, logical_names, strict=True)):
                info = p.getJointInfo(robot, joint)
                force = ARM_MOTOR_FORCE_NM[logical]
                if info[10] > 0:
                    force = min(force, info[10])
                limit = HARDWARE_JOINT_LIMITS_DEG[DMP_JOINT_NAMES[column]]
                desired_velocity = reference_velocity[column] + 4.0 * (
                    command[column] - actual[column]
                )
                directional_speed = math.radians(
                    limit.speed_positive if desired_velocity >= 0 else limit.speed_negative
                )
                desired_velocity = float(
                    np.clip(desired_velocity, -directional_speed, directional_speed)
                )
                acceleration_step = math.radians(limit.acceleration or 1e9) * PHYSICS_DT
                motor_velocity[column] += float(
                    np.clip(
                        desired_velocity - motor_velocity[column],
                        -acceleration_step,
                        acceleration_step,
                    )
                )
                p.setJointMotorControl2(
                    robot,
                    joint,
                    p.VELOCITY_CONTROL,
                    targetVelocity=float(motor_velocity[column] * JOINT_MAPPING[column][2]),
                    force=force,
                )
            p.setJointMotorControl2(
                robot,
                wrist_joint,
                p.POSITION_CONTROL,
                targetPosition=0.0,
                force=ARM_MOTOR_FORCE_NM["wrist_rotation"],
                maxVelocity=max_velocity_rad_s("wrist_rotation", LEFT_ARM_LIMITS_DEG),
            )
            for logical, target in finger_joint_angles_rad(curl).items():
                p.setJointMotorControl2(
                    robot,
                    finger_joints[logical],
                    p.POSITION_CONTROL,
                    targetPosition=target,
                    force=FINGER_MOTOR_FORCE_NM,
                    positionGain=FINGER_POSITION_GAIN,
                    velocityGain=FINGER_VELOCITY_GAIN,
                    maxVelocity=FINGER_PREVIEW_SPEED_RAD_S,
                )

        clock = 0.0
        paused = False
        if not headless:
            speed_control = p.addUserDebugParameter("Playback speed (x safe)", 0.25, 1.0, speed)
            reset_control = p.addUserDebugParameter("Reset playback", 1, 0, 0)
            pause_control = p.addUserDebugParameter("Play / pause", 1, 0, 0)
            last_reset = p.readUserDebugParameter(reset_control)
            last_pause = p.readUserDebugParameter(pause_control)
            print("Controls: constraint-safe speed; Reset/Play-pause buttons; R and Space keys")

        while p.isConnected() and (not completed or not headless):
            if not headless:
                events = p.getKeyboardEvents()
                reset_value = p.readUserDebugParameter(reset_control)
                pause_value = p.readUserDebugParameter(pause_control)
                if reset_value != last_reset or events.get(ord("r"), 0) & p.KEY_WAS_TRIGGERED:
                    clock = 0.0
                    paused = False
                    last_reset = reset_value
                if pause_value != last_pause or events.get(ord(" "), 0) & p.KEY_WAS_TRIGGERED:
                    paused = not paused
                    last_pause = pause_value
                current_speed = float(p.readUserDebugParameter(speed_control))
                if paused:
                    time.sleep(0.02)
                    continue
            else:
                current_speed = speed

            command = np.asarray(spline(min(clock, safe_duration)), dtype=float)
            phase_index = min(
                len(phase_names) - 1,
                int(np.searchsorted(phase_times[1:], clock, side="right")),
            )
            if auto_grasp and not released:
                if phase_index == 1 and not grasped:
                    phase_progress = (clock - phase_times[1]) / max(
                        phase_times[2] - phase_times[1], 1e-9
                    )
                    curl = 1.5 * float(np.clip(phase_progress, 0.0, 1.0))
                elif phase_index in (2, 3) or grasped:
                    curl = 1.5
                else:
                    curl = 0.0
            else:
                curl = 0.0
            actual_before = np.asarray(
                [
                    p.getJointState(robot, joint)[0] / JOINT_MAPPING[column][2]
                    for column, joint in enumerate(joint_ids)
                ]
            )
            reference_velocity = np.asarray(spline(min(clock, safe_duration), 1))
            command_motors(command, reference_velocity * current_speed, actual_before, curl)
            p.stepSimulation()

            actual = np.asarray(
                [
                    p.getJointState(robot, joint)[0] / JOINT_MAPPING[column][2]
                    for column, joint in enumerate(joint_ids)
                ]
            )
            commanded_rows.append(command.copy())
            actual_rows.append(actual)
            motor_velocity_rows.append(motor_velocity.copy())
            time_rows.append(len(time_rows) * PHYSICS_DT)

            if not motion_only:
                cup_position = np.asarray(p.getBasePositionAndOrientation(scene.target_body)[0])
                grip_position = _grip_position(robot, hand_link)
                cup_distance = float(np.linalg.norm(grip_position - cup_position))
                target_distance = float(
                    np.linalg.norm(cup_position - np.asarray(scene.target_destination_position))
                )
                minimum_cup_distance = min(minimum_cup_distance, cup_distance)
                minimum_target_distance = min(minimum_target_distance, target_distance)
                contacts = p.getContactPoints(bodyA=robot, bodyB=scene.target_body)
                valid_contact = any(point[3] in hand_contact_links for point in contacts)
                contact_detected |= valid_contact
                phase_cup_distances[phase_index] = min(
                    phase_cup_distances[phase_index], cup_distance
                )
                phase_target_distances[phase_index] = min(
                    phase_target_distances[phase_index], target_distance
                )
                phase_contacts[phase_index] |= valid_contact
            else:
                cup_distance = target_distance = math.nan
                valid_contact = False

            if (
                auto_grasp
                and not grasped
                and phase_index <= 1
                and cup_distance
                <= SAFE_REACH_DISTANCE_M + CONTACT_PROXIMITY_TOLERANCE_M
                and valid_contact
            ):
                grasp_constraint = _create_contact_grasp(scene, hand_link)
                grasped = True
            if grasped:
                moved = float(
                    np.linalg.norm(cup_position - np.asarray(scene.target_start_position))
                )
                scene_distance = float(
                    np.linalg.norm(
                        np.asarray(scene.target_destination_position)
                        - np.asarray(scene.target_start_position)
                    )
                )
                transported |= moved >= 0.5 * scene_distance
            if (
                auto_grasp
                and grasped
                and not released
                and phase_index == 3
                and target_distance <= TARGET_RADIUS_M + 0.02
            ):
                if grasp_constraint is not None:
                    p.removeConstraint(grasp_constraint)
                    grasp_constraint = None
                scene.set_target_robot_collision(True)
                released = True
            if released and phase_index == len(phase_names) - 1:
                retreated |= cup_distance > SAFE_REACH_DISTANCE_M

            clock += current_speed * PHYSICS_DT
            if clock >= safe_duration:
                if loop:
                    completed = True
                    clock = 0.0
                elif headless:
                    completed = True
                    break
                else:
                    completed = True
                    clock = safe_duration
                    paused = True
            if not headless:
                time.sleep(PHYSICS_DT)
    finally:
        if p.isConnected(connection):
            p.disconnect(connection)

    commanded = np.asarray(commanded_rows)
    actual = np.asarray(actual_rows)
    motor_velocity_commands = np.asarray(motor_velocity_rows)
    times = np.asarray(time_rows)
    error_deg = np.degrees(actual - commanded)
    command_velocity = np.gradient(np.degrees(commanded), PHYSICS_DT, axis=0)
    actual_velocity = np.gradient(np.degrees(actual), PHYSICS_DT, axis=0)
    command_acceleration = np.gradient(command_velocity, PHYSICS_DT, axis=0)
    actual_acceleration = np.gradient(actual_velocity, PHYSICS_DT, axis=0)
    motor_velocity_deg_s = np.degrees(motor_velocity_commands)
    motor_acceleration = np.gradient(motor_velocity_deg_s, PHYSICS_DT, axis=0)
    lower_rad, upper_rad = JOINT_LIMITS_RAD.T
    tolerance_rad = math.radians(_POSITION_LIMIT_TOLERANCE_DEG)
    position_limit_violations = int(
        np.count_nonzero(
            (commanded < lower_rad - tolerance_rad)
            | (commanded > upper_rad + tolerance_rad)
            | (actual < lower_rad - tolerance_rad)
            | (actual > upper_rad + tolerance_rad)
        )
    )
    result = PlaybackResult(
        method=method,
        motion_only=motion_only,
        samples=len(trajectory),
        clipped_values=clipped,
        joint_limit_violations=position_limit_violations,
        completed=completed,
        recorded_duration_s=float(recorded_timestamps[-1]),
        constraint_safe_duration_s=safe_duration,
        simulated_duration_s=float(len(commanded) * PHYSICS_DT),
        command_actual_rmse_deg=float(np.sqrt(np.mean(error_deg**2))),
        maximum_tracking_error_deg=float(np.max(np.abs(error_deg))),
        command_max_velocity_deg_s=tuple(np.max(np.abs(command_velocity), axis=0)),
        actual_max_velocity_deg_s=tuple(np.max(np.abs(actual_velocity), axis=0)),
        command_max_acceleration_deg_s2=tuple(np.max(np.abs(command_acceleration), axis=0)),
        actual_max_acceleration_deg_s2=tuple(np.max(np.abs(actual_acceleration), axis=0)),
        motor_command_max_velocity_deg_s=tuple(
            np.max(np.abs(motor_velocity_deg_s), axis=0)
        ),
        motor_command_max_acceleration_deg_s2=tuple(
            np.max(np.abs(motor_acceleration), axis=0)
        ),
        minimum_cup_distance_m=None if motion_only else minimum_cup_distance,
        minimum_target_distance_m=None if motion_only else minimum_target_distance,
        phase_minimum_cup_distance_m=(
            tuple(None for _ in phase_names)
            if motion_only
            else tuple(map(float, phase_cup_distances))
        ),
        phase_minimum_target_distance_m=(
            tuple(None for _ in phase_names)
            if motion_only
            else tuple(map(float, phase_target_distances))
        ),
        phase_contact_detected=tuple(map(bool, phase_contacts)),
        contact_detected=contact_detected,
        grasped=grasped,
        transported=transported,
        released=released,
        retreated=retreated,
    )
    if report_path is not None:
        _write_diagnostics(
            Path(report_path),
            result,
            phase_names=phase_names,
            phase_scales=phase_scales,
            phase_times=phase_times,
            model_path=model_path,
            commanded=commanded,
            actual=actual,
            motor_velocity=motor_velocity_commands,
            times=times,
            kinematic_diagnostics=kinematic_diagnostics,
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument(
        "--method", choices=("direct", "single", "multi", "phase", "hybrid"), default="phase"
    )
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--auto-grasp", action="store_true")
    parser.add_argument(
        "--motion-only",
        action="store_true",
        help="hide cup/target and disable all grasp/release evaluation",
    )
    parser.add_argument("--report", type=Path)
    args = parser.parse_args(argv)
    enable_ctrl_break_as_interrupt(stdin_stop=True)
    try:
        result = run_playback(
            args.model,
            method=args.method,
            speed=args.speed,
            loop=args.loop,
            headless=args.headless,
        auto_grasp=args.auto_grasp,
        motion_only=args.motion_only,
        report_path=args.report,
        )
    except (OSError, ValueError, KeyError) as error:
        print(f"Trained DMP playback failed: {error}", flush=True)
        return 1
    print(json.dumps(asdict(result), indent=2), flush=True)
    return 0


if __name__ == "__main__":
    with contextlib.suppress(KeyboardInterrupt):
        raise SystemExit(main())
